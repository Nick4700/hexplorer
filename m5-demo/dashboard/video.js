// Video panel (promise P5). Reads the MJPEG stream itself (fetch + multipart parser) instead of an <img>, so it can
// measure what the promise is about: resolution, frame rate and delay. Delay uses the X-Timestamp header of each
// part when it is wall-clock time (the test stream; the ESP32-CAM's timestamp is uptime, so then delay shows n/a).
// If the stream refuses fetch (no CORS), it falls back to a plain <img> (picture, but no numbers).

export class MjpegView {
  constructor(canvas, statsEl, infoEl) {
    this.canvas = canvas; this.ctx = canvas.getContext('2d');
    this.statsEl = statsEl; this.infoEl = infoEl;
    this.ctrl = null; this.frames = []; this.delay = null; this.w = 0; this.h = 0; this.img = null;
    setInterval(() => this.report(), 500);
  }

  stop() { if (this.ctrl) this.ctrl.abort(); this.ctrl = null; if (this.img) { this.img.remove(); this.img = null; } }

  async start(url) {
    this.stop();
    this.url = url; this.frames = []; this.delay = null; this.mode = 'connecting';
    const ctrl = new AbortController(); this.ctrl = ctrl;
    try {
      const res = await fetch(url, { signal: ctrl.signal, cache: 'no-store' });
      const ct = res.headers.get('content-type') || '';
      const m = /boundary=("?)([^";]+)\1/i.exec(ct);
      this.mode = 'mjpeg';
      await this.pump(res.body.getReader(), m ? m[2] : null, ctrl);
    } catch (e) {
      if (ctrl.signal.aborted) return;
      this.mode = 'img';
      this.fallbackImg(url);
    }
  }

  fallbackImg(url) {
    const img = document.createElement('img');
    img.src = url; img.style.display = 'none';
    document.body.appendChild(img); this.img = img;
    const draw = () => { if (this.img !== img) return;
      if (img.naturalWidth) { this.ctx.drawImage(img, 0, 0, this.canvas.width, this.canvas.height); this.w = img.naturalWidth; this.h = img.naturalHeight; }
      requestAnimationFrame(draw); };
    img.onerror = () => { this.mode = 'error'; };
    draw();
  }

  async pump(reader, boundary, ctrl) {
    let buf = new Uint8Array(0);
    const dec = new TextDecoder('latin1');
    const append = (a, b) => { const c = new Uint8Array(a.length + b.length); c.set(a); c.set(b, a.length); return c; };
    const find = (hay, needle, from) => {
      outer: for (let i = from; i <= hay.length - needle.length; i++) {
        for (let j = 0; j < needle.length; j++) if (hay[i + j] !== needle[j]) continue outer;
        return i;
      }
      return -1;
    };
    const CRLF2 = new Uint8Array([13, 10, 13, 10]);
    while (!ctrl.signal.aborted) {
      const { value, done } = await reader.read();
      if (done) break;
      buf = append(buf, value);
      for (;;) {
        const hEnd = find(buf, CRLF2, 0);
        if (hEnd < 0) break;
        const head = dec.decode(buf.subarray(0, hEnd));
        const len = /content-length:\s*(\d+)/i.exec(head);
        const ts = /x-timestamp:\s*([\d.]+)/i.exec(head);
        let start = hEnd + 4, end;
        if (len) {
          end = start + parseInt(len[1], 10);
          if (buf.length < end) break;
        } else {  // no length: look for the JPEG end marker
          end = -1;
          for (let i = start; i < buf.length - 1; i++) if (buf[i] === 0xFF && buf[i + 1] === 0xD9) { end = i + 2; break; }
          if (end < 0) break;
        }
        const jpg = buf.slice(start, end);
        buf = buf.slice(end);
        // skip to the next boundary line
        const nb = find(buf, new TextEncoder().encode('--'), 0);
        if (nb > 0) buf = buf.slice(nb);
        this.show(jpg, ts ? parseFloat(ts[1]) : null);
      }
    }
  }

  async show(jpg, ts) {
    try {
      const bmp = await createImageBitmap(new Blob([jpg], { type: 'image/jpeg' }));
      this.w = bmp.width; this.h = bmp.height;
      this.ctx.drawImage(bmp, 0, 0, this.canvas.width, this.canvas.height);
      bmp.close && bmp.close();
      const now = performance.now();
      this.frames.push(now);
      while (this.frames.length && now - this.frames[0] > 2000) this.frames.shift();
      if (ts != null) {
        const d = Date.now() / 1000 - ts;
        this.delay = Math.abs(d) < 30 ? d : null;
      }
    } catch (e) { /* skip a bad frame */ }
  }

  report() {
    const now = performance.now();
    const n = this.frames.filter(t => now - t <= 2000).length;
    const fps = n / 2;
    const ok = (c) => `<span class="${c ? 'ok' : 'no'}">${c ? '✓' : '✗'}</span>`;
    if (this.mode === 'mjpeg') {
      const resOk = this.w >= 320 && this.h >= 240, fpsOk = fps >= 10, dOk = this.delay != null && this.delay <= 1;
      this.statsEl.innerHTML =
        `<span><b>${this.w}×${this.h}</b> ${ok(resOk)}</span><span><b>${fps.toFixed(0)} fps</b> ${ok(fpsOk)}</span>` +
        `<span>delay <b>${this.delay == null ? 'n/a' : (this.delay * 1000).toFixed(0) + ' ms'}</b> ${this.delay == null ? '' : ok(dOk)}</span>`;
      this.infoEl.textContent = n ? 'live' : 'waiting for frames';
    } else if (this.mode === 'img') {
      this.statsEl.innerHTML = `<span><b>${this.w}×${this.h}</b> (picture only: no fps or delay without CORS)</span>`;
      this.infoEl.textContent = 'MJPEG via <img>';
    } else if (this.mode === 'error') {
      this.statsEl.textContent = 'no stream at this URL';
      this.infoEl.textContent = 'not connected';
    } else {
      this.infoEl.textContent = this.mode || '–';
    }
  }
}
