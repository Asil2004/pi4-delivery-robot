/**
 * ble_bridge.js — Web Bluetooth (BLE) GATT client for ESP32-S3 Nordic-UART bridge.
 * Works directly from Android Chrome on HTTPS (zero Mixed Content, zero Hotspot needed!).
 */

export const UART_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
export const UART_RX_UUID      = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"; // Write -> ESP32
export const UART_TX_UUID      = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"; // Notify <- ESP32

export class BleBridge {
  constructor(callbacks = {}) {
    this.device = null;
    this.rxChar = null;
    this.txChar = null;
    this.connected = false;
    this.writing = false;
    this.pendingLine = null;
    this.lastStatusText = "";
    this.onStatusChange = callbacks.onStatusChange || (() => {});
    this.onMessage = callbacks.onMessage || (() => {});
    this.encoder = new TextEncoder();
    this.decoder = new TextDecoder();
    this.rxBuffer = "";
    this.lastSendMs = 0;
  }

  static isSupported() {
    return typeof navigator !== "undefined" && Boolean(navigator.bluetooth);
  }

  async connect() {
    if (!BleBridge.isSupported()) {
      throw new Error("Ushbu brauzer Web Bluetooth ni qo'llab-quvvatlamaydi (Android Chrome ishlating)");
    }
    this.device = await navigator.bluetooth.requestDevice({
      filters: [{ namePrefix: "StreetRobot" }, { services: [UART_SERVICE_UUID] }],
      optionalServices: [UART_SERVICE_UUID],
    });
    this.device.addEventListener("gattserverdisconnected", () => this._handleDisconnect());

    const server = await this.device.gatt.connect();
    const service = await server.getPrimaryService(UART_SERVICE_UUID);
    this.rxChar = await service.getCharacteristic(UART_RX_UUID);
    this.txChar = await service.getCharacteristic(UART_TX_UUID);
    await this.txChar.startNotifications();
    this.txChar.addEventListener("characteristicvaluechanged", (ev) => this._handleNotify(ev));

    this.connected = true;
    this.onStatusChange(true, this.device.name || "StreetRobot-ESP32");
    // Disable Uno internal gyro yaw-hold so smartphone GPS+compass+gyro owns heading
    await this.sendLine("H,0");
    await this.sendLine("PING");
    return true;
  }

  async disconnect() {
    try {
      if (this.connected) {
        await this.sendLine("STOP");
      }
      if (this.device && this.device.gatt && this.device.gatt.connected) {
        this.device.gatt.disconnect();
      }
    } finally {
      this._handleDisconnect();
    }
  }

  _handleDisconnect() {
    const wasConnected = this.connected;
    this.connected = false;
    this.rxChar = null;
    this.txChar = null;
    this.pendingLine = null;
    this.writing = false;
    if (wasConnected) {
      this.onStatusChange(false, "BLE uzildi");
    }
  }

  _handleNotify(event) {
    const chunk = this.decoder.decode(event.target.value);
    this.rxBuffer += chunk;
    let nl = this.rxBuffer.indexOf("\n");
    while (nl >= 0) {
      const line = this.rxBuffer.slice(0, nl).trim();
      this.rxBuffer = this.rxBuffer.slice(nl + 1);
      if (line) {
        this.lastStatusText = line;
        this.onMessage(line);
      }
      nl = this.rxBuffer.indexOf("\n");
    }
  }

  async sendVelocity(vx, vy, wz, force = false) {
    const now = performance.now();
    if (!force && (now - this.lastSendMs) < 55) return; // <= ~18 Hz
    this.lastSendMs = now;
    const line = `V,${Number(vx).toFixed(3)},${Number(vy).toFixed(3)},${Number(wz).toFixed(3)}`;
    await this.sendLine(line);
  }

  async sendAux(ch, val) {
    const c = Math.max(1, Math.min(4, Math.round(Number(ch) || 1)));
    const v = Math.max(0, Math.min(255, Math.round(Number(val) || 0)));
    await this.sendLine(`AUX,${c},${v}`);
  }

  async sendLine(line) {
    if (!this.connected || !this.rxChar) return false;
    const clean = String(line).trim() + "\n";
    if (this.writing) {
      // Keep only the freshest command while BLE GATT write is in-flight
      this.pendingLine = clean;
      return true;
    }
    this.writing = true;
    try {
      const bytes = this.encoder.encode(clean);
      if (this.rxChar.writeValueWithoutResponse) {
        await this.rxChar.writeValueWithoutResponse(bytes);
      } else {
        await this.rxChar.writeValue(bytes);
      }
      return true;
    } catch (_err) {
      if (!this.device?.gatt?.connected) {
        this._handleDisconnect();
      }
      return false;
    } finally {
      this.writing = false;
      if (this.pendingLine && this.connected) {
        const next = this.pendingLine;
        this.pendingLine = null;
        this.sendLine(next);
      }
    }
  }
}
