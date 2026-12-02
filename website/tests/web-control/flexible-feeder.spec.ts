import { expect, test } from "@playwright/test";

test.beforeEach(async ({ page }) => {
  await page.addInitScript(() => {
    class Socket {
      static OPEN = 1;
      readyState = 0;
      listeners: Record<string, ((event: any) => void)[]> = {};
      sent: any[] = [];
      constructor() {
        (window as any).feederSocket = this;
        setTimeout(() => { this.readyState = 1; this.emit("open", {}); }, 10);
      }
      addEventListener(type: string, callback: (event: any) => void) { (this.listeners[type] ||= []).push(callback); }
      emit(type: string, event: any) { for (const callback of this.listeners[type] || []) callback(event); }
      send(data: string) { this.sent.push(JSON.parse(data)); }
      close() { this.readyState = 3; this.emit("close", {}); }
    }
    (window as any).WebSocket = Socket;
  });
});

test("manual feeder sends only an empty trigger and reports errors without replay", async ({ page }, info) => {
  await page.goto("/");
  const card = page.getByRole("region", { name: "柔性供料器" });
  const button = card.getByRole("button", { name: "触发供料" });
  await expect(button).toBeDisabled();
  const emit = async (event: any) => page.evaluate(event => {
    (window as any).feederSocket.emit("message", { data: JSON.stringify(event) });
  }, event);
  await emit({ type: "hello", read_only: false });
  const statusRequest = await page.evaluate(() => (window as any).feederSocket.sent.find((m: any) => m.type === "flexible_feeder_status"));
  await emit({ type: "flexible_feeder_state", request_id: statusRequest.request_id,
    operation: "status", success: true, available: true, pulse_ms: 20 });
  await expect(card).toContainText("20 ms");
  await expect(button).toBeEnabled();
  expect(await card.locator("input").count()).toBe(0);
  await card.screenshot({ path: info.outputPath("flexible-feeder.png") });
  await button.click();
  const trigger = await page.evaluate(() => (window as any).feederSocket.sent.at(-1));
  expect(Object.keys(trigger).sort()).toEqual(["request_id", "type"]);
  expect(trigger.type).toBe("flexible_feeder_trigger");
  await expect(card.getByRole("button")).toBeDisabled();
  await emit({ type: "flexible_feeder_state", request_id: trigger.request_id, operation: "trigger",
    success: true, available: true, pulse_ms: 20, busy: false, message: "已发送触发命令（20 ms）" });
  await expect(card).toContainText("已发送触发命令（20 ms）");
  await expect(button).toBeEnabled();
  await button.click();
  const second = await page.evaluate(() => (window as any).feederSocket.sent.at(-1));
  await emit({ type: "flexible_feeder_state", request_id: second.request_id, operation: "trigger",
    success: false, available: false, pulse_ms: 20, message: "发送失败，执行结果未知；未自动重发" });
  await expect(card).toContainText("发送失败，执行结果未知；未自动重发");
  await expect(button).toBeDisabled();
  await page.waitForTimeout(2100);
  expect(await page.evaluate(() => (window as any).feederSocket.sent.filter((m: any) => m.type === "flexible_feeder_trigger").length)).toBe(2);
  await page.evaluate(() => (window as any).feederSocket.close());
  await expect(card).toContainText("连接中断");
  await expect(button).toBeDisabled();
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= document.documentElement.clientWidth)).toBe(true);
});

test("optional offline feeder keeps its errors inside its own card", async ({ page }) => {
  await page.goto("/");
  const original = await page.locator("#result").textContent();
  await page.waitForFunction(() => (window as any).feederSocket.sent.some((m: any) => m.type === "flexible_feeder_status"));
  await page.evaluate(() => {
    const socket = (window as any).feederSocket;
    const request = socket.sent.find((m: any) => m.type === "flexible_feeder_status");
    socket.emit("message", { data: JSON.stringify({ type: "error", request_id: request.request_id,
      code: "flexible_feeder_unavailable", message: "供料器服务未启动" }) });
  });
  await expect(page.getByRole("region", { name: "柔性供料器" })).toContainText("供料器服务未启动");
  await expect(page.locator("#result")).toHaveText(original!);
  await expect(page.getByRole("button", { name: "触发供料" })).toBeDisabled();
});

test("read-only browser can inspect configuration but cannot trigger", async ({ page }) => {
  await page.goto("/");
  await page.evaluate(() => {
    const socket = (window as any).feederSocket;
    const status = socket.sent.find((m: any) => m.type === "flexible_feeder_status");
    for (const data of [{ type: "hello", read_only: true }, {
      type: "flexible_feeder_state", request_id: status.request_id, operation: "status",
      success: true, available: true, pulse_ms: 35,
    }]) socket.emit("message", { data: JSON.stringify(data) });
  });
  const card = page.getByRole("region", { name: "柔性供料器" });
  await expect(card).toContainText("35 ms");
  await expect(card.getByRole("button", { name: "触发供料" })).toBeDisabled();
});
