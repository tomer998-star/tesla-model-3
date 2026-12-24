// Model 3 viewer, part 5: a synthesised electric motor. Nothing is recorded; it only starts after a tap on the sound button.
'use strict';
class Motor {
  constructor() { this.on = false; }
  start() { if (!this.ac) this.build(); this.ac.resume?.(); this.on = true; }
  stop() { this.on = false; }
  build() { const AC = window.AudioContext || window.webkitAudioContext, ac = this.ac = new AC(), sr = ac.sampleRate, out = this.out = ac.createGain(); out.gain.value = 0; const cp = ac.createDynamicsCompressor(); cp.threshold.value = -18; cp.ratio.value = 4; out.connect(cp); cp.connect(ac.destination);
    // hum of the turning field, its harmonics, the whine of the first gear pair and the noise of the road
    const osc = (type, g) => { const o = ac.createOscillator(), q = ac.createGain(); o.type = type; o.frequency.value = 40; q.gain.value = g; o.connect(q); q.connect(out); o.start(); return [o, q]; }; [this.a, this.ga] = osc('sine', .0);[this.b, this.gb] = osc('triangle', .0);[this.c, this.gc] = osc('sine', .0);[this.d, this.gd] = osc('sine', .0);
    let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647, N = ac.createBuffer(1, sr * 2, sr), n = N.getChannelData(0); let b = 0; for (let i = 0; i < n.length; i++) { b = b * .97 + (rnd() * 2 - 1) * .24; n[i] = b; } const s = ac.createBufferSource(); s.buffer = N; s.loop = true; this.lp = ac.createBiquadFilter(); this.lp.type = 'lowpass'; this.lp.frequency.value = 200; this.gn = ac.createGain(); this.gn.gain.value = 0; s.connect(this.lp); this.lp.connect(this.gn); this.gn.connect(out); s.start(); }
  tick(f = 1900, g = .12) { if (!this.on || !this.ac) return; const ac = this.ac, t = ac.currentTime, o = ac.createOscillator(), q = ac.createGain(); o.type = 'triangle'; o.frequency.setValueAtTime(f, t); o.frequency.exponentialRampToValueAtTime(f * .35, t + .05); q.gain.setValueAtTime(g, t); q.gain.exponentialRampToValueAtTime(.0001, t + .07); o.connect(q); q.connect(ac.destination); o.start(t); o.stop(t + .08); }
  // v: km/h, load: -1..1, level: 0..1
  set(v, load, level) { if (!this.ac) return; const t = this.ac.currentTime, r = v * 73 / 60, k = this.on ? level * smooth(v / 5) : 0, q = .25 + .75 * abs(load), S = (p, x, y = .05) => p.setTargetAtTime(x, t, y); S(this.a.frequency, 30 + r * 3); S(this.b.frequency, 60 + r * 6); S(this.c.frequency, 60 + r * 18); S(this.d.frequency, 90 + r * 31); S(this.ga.gain, .10 * q); S(this.gb.gain, .035 * q); S(this.gc.gain, .022 * q); S(this.gd.gain, .012 * q * (1 - smooth((v - 120) / 80) * .6)); S(this.lp.frequency, 120 + v * 9); S(this.gn.gain, min(1, v / 110) * .55); S(this.out.gain, k * .55, .09); }
}
