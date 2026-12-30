// 오르골 '징글벨'(1857년 곡, 저작권 만료). 음원 파일 없이 브라우저가 소리를 만든다.
const NOTE = { G3: 196, C4: 261.6, D4: 293.7, E4: 329.6, F4: 349.2, G4: 392, A4: 440, B4: 493.9, C5: 523.3 };
// [음, 박자]
const TUNE = 'E4 1 E4 1 E4 2 E4 1 E4 1 E4 2 E4 1 G4 1 C4 1.5 D4 .5 E4 4 F4 1 F4 1 F4 1.5 F4 .5 F4 1 E4 1 E4 1 E4 .5 E4 .5 E4 1 D4 1 D4 1 E4 1 D4 2 G4 2 '
  + 'E4 1 E4 1 E4 2 E4 1 E4 1 E4 2 E4 1 G4 1 C4 1.5 D4 .5 E4 4 F4 1 F4 1 F4 1.5 F4 .5 F4 1 E4 1 E4 1 E4 .5 E4 .5 G4 1 G4 1 F4 1 D4 1 C4 4';
const BASS = ['C4', 'C4', 'C4', 'C4', 'F4', 'C4', 'D4', 'G3', 'C4', 'C4', 'C4', 'C4', 'F4', 'C4', 'G3', 'C4'];
const BEAT = 0.34;

let context = null, timer = 0;
function bell(at, freq, volume, length) {
  for (const [ratio, level] of [[1, 1], [2.76, 0.22], [5.4, 0.08]]) {
    const o = context.createOscillator(), g = context.createGain();
    o.frequency.value = freq * ratio;
    g.gain.setValueAtTime(0, at);
    g.gain.linearRampToValueAtTime(volume * level, at + 0.004);
    g.gain.exponentialRampToValueAtTime(0.0001, at + length / ratio ** 0.5);
    o.connect(g).connect(context.destination);
    o.start(at);
    o.stop(at + length);
  }
}
function play() {
  const words = TUNE.split(' '), start = context.currentTime + 0.1;
  let beat = 0;
  for (let i = 0; i < words.length; i += 2) { bell(start + beat * BEAT, NOTE[words[i]] * 2, 0.11, 1.6); beat += +words[i + 1]; }
  BASS.forEach((n, bar) => { bell(start + bar * 4 * BEAT, NOTE[n], 0.05, 1.8); bell(start + (bar * 4 + 2) * BEAT, NOTE[n] * 1.5, 0.03, 1.4); });
  timer = setTimeout(play, (beat + 4) * BEAT * 1000);
}
export function setMusic(on) {
  clearTimeout(timer);
  context?.close();
  context = null;
  if (on) { context = new AudioContext(); play(); }
}
