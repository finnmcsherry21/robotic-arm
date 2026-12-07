const encoder = new TextEncoder();

export function serialSupported() {
  return typeof navigator !== "undefined" && !!navigator.serial && window.isSecureContext;
}

function delay(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

// USB link to the Mega. The page sends one plain line per command.
export class ArmLink {
  constructor(onLine) {
    this.onLine = onLine;
    this.port = null;
    this.writer = null;
    this.reader = null;
    this.inbox = [];
    this.chain = Promise.resolve();
    this.reading = false;
    this.dead = true;
    this._onDisconnect = null;
  }

  get connected() {
    return !!this.port;
  }

  async connect() {
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200, dataBits: 8, stopBits: 1, parity: "none", bufferSize: 255 });
    try {
      await port.setSignals({ dataTerminalReady: false, requestToSend: false });
    } catch {
      /* some USB chips ignore these signals */
    }
    this.dead = false;
    this.port = port;
    this.writer = port.writable.getWriter();
    this.reader = port.readable.getReader();
    this.reading = true;
    this.inbox = [];
    this._onDisconnect = (event) => {
      if (event.target === port) this.finish();
    };
    navigator.serial.addEventListener("disconnect", this._onDisconnect);
    this.pump();
  }

  async pump() {
    const decoder = new TextDecoder();
    let buf = "";
    try {
      while (this.reading && this.reader) {
        const { value, done } = await this.reader.read();
        if (done) break;
        buf += decoder.decode(value, { stream: true });
        let nl;
        while ((nl = buf.indexOf("\n")) >= 0) {
          const line = buf.slice(0, nl).replace(/\r/g, "").trim();
          buf = buf.slice(nl + 1);
          if (!line) continue;
          this.inbox.push(line);
          if (this.inbox.length > 30) this.inbox.shift();
          this.onLine(line);
        }
        if (buf.length > 180) buf = "";
      }
    } catch {
      /* unplugged or cancelled */
    }
    this.finish();
  }

  send(line) {
    const bytes = encoder.encode(line + "\n");
    this.chain = this.chain
      .then(async () => {
        if (this.writer) await this.writer.write(bytes);
      })
      .catch(() => {});
  }

  async waitFor(pred, ms) {
    const start = performance.now();
    while (performance.now() - start < ms) {
      const i = this.inbox.findIndex(pred);
      if (i >= 0) return this.inbox.splice(i, 1)[0];
      await delay(25);
    }
    return null;
  }

  finish() {
    if (this.dead) return;
    this.dead = true;
    this.reading = false;
    const port = this.port;
    const reader = this.reader;
    const writer = this.writer;
    this.port = null;
    this.reader = null;
    this.writer = null;
    if (this._onDisconnect) {
      navigator.serial.removeEventListener("disconnect", this._onDisconnect);
      this._onDisconnect = null;
    }
    reader?.cancel().catch(() => {});
    try {
      writer?.releaseLock();
    } catch {
      /* lock already gone */
    }
    port?.close().catch(() => {});
    this.onLine("__closed__");
  }

  disconnect() {
    this.finish();
  }
}
