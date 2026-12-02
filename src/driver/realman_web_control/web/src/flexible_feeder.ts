import "./flexible_feeder.css";

type Message = Record<string, any>;
type Pending = { operation: "status" | "trigger"; deadline: number };

/** Manual control only. Duration always comes from the ROS node. */
export class FlexibleFeederControl {
  private button: HTMLButtonElement;
  private status: HTMLElement;
  private duration: HTMLElement;
  private result: HTMLElement;
  private connected = false;
  private readOnly = true;
  private available = false;
  private busyUntil = 0;
  private pollTimer = 0;
  private busyTimer = 0;
  private pending = new Map<string, Pending>();

  constructor(root: HTMLElement, private send: (message: Message) => void) {
    root.innerHTML = `<div class="feeder-controls"><span class="muted">脉冲时长：<strong data-feeder-duration>—</strong></span><button class="button primary" type="button" data-feeder-trigger disabled>触发供料</button></div><p class="feeder-status muted" data-feeder-status role="status">等待连接</p><p class="feeder-result" data-feeder-result aria-live="polite"></p>`;
    this.button = root.querySelector("[data-feeder-trigger]")!;
    this.status = root.querySelector("[data-feeder-status]")!;
    this.duration = root.querySelector("[data-feeder-duration]")!;
    this.result = root.querySelector("[data-feeder-result]")!;
    this.button.onclick = () => {
      if (this.button.disabled) return;
      this.result.textContent = "正在发送…";
      this.result.dataset.error = "false";
      this.request("trigger");
    };
  }

  connect() {
    this.disconnect();
    this.connected = true;
    this.status.textContent = "正在查询供料器…";
    this.request("status");
    this.pollTimer = window.setInterval(() => {
      const now = performance.now();
      for (const [id, item] of this.pending) {
        if (now < item.deadline) continue;
        this.pending.delete(id);
        this.available = false;
        this.status.textContent = "供料器响应超时";
        if (item.operation === "trigger") {
          this.result.textContent = "触发结果未知，请先确认设备状态";
          this.result.dataset.error = "true";
        }
      }
      // Status queries are read-only. Trigger requests are never retried.
      if (!this.pending.size) this.request("status");
      this.update();
    }, 2000);
  }

  disconnect() {
    window.clearInterval(this.pollTimer);
    window.clearTimeout(this.busyTimer);
    if ([...this.pending.values()].some(item => item.operation === "trigger")) {
      this.result.textContent = "连接中断，触发结果未知，请先确认设备状态";
      this.result.dataset.error = "true";
    }
    this.pending.clear();
    this.connected = false;
    this.readOnly = true;
    this.available = false;
    this.duration.textContent = "—";
    this.status.textContent = "连接中断";
    this.update();
  }

  receive(message: Message) {
    if (message.type === "hello") {
      this.readOnly = Boolean(message.read_only);
      this.update();
      return false;
    }
    const item = this.pending.get(message.request_id);
    if (!item || !["flexible_feeder_state", "error"].includes(message.type)) return false;
    this.pending.delete(message.request_id);
    const validDuration = Number.isInteger(message.pulse_ms) && message.pulse_ms > 0;
    this.available = message.available === true && validDuration;
    this.duration.textContent = validDuration ? `${message.pulse_ms} ms` : "—";
    this.status.textContent = this.available ? "串口已连接" : (message.message || "供料器不可用");
    this.busyUntil = message.busy && validDuration ? performance.now() + message.pulse_ms : 0;
    window.clearTimeout(this.busyTimer);
    if (this.busyUntil) this.busyTimer = window.setTimeout(() => this.update(), Math.min(message.pulse_ms + 1, 2147483647));
    if (item.operation === "trigger") {
      this.result.textContent = message.message || (message.success ? "触发命令已发送" : "触发失败");
      this.result.dataset.error = String(message.success !== true);
    }
    this.update();
    return true;
  }

  private request(operation: "status" | "trigger") {
    if (!this.connected) return;
    const request_id = crypto.randomUUID();
    this.pending.set(request_id, { operation, deadline: performance.now() + 4500 });
    this.send({ type: `flexible_feeder_${operation}`, request_id });
    this.update();
  }

  private update() {
    const triggering = [...this.pending.values()].some(item => item.operation === "trigger");
    this.button.disabled = !this.connected || this.readOnly || !this.available || triggering || performance.now() < this.busyUntil;
    this.button.textContent = triggering ? "正在触发…" : "触发供料";
  }
}
