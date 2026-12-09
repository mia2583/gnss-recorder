// NMEA(RMC·GST·GGA) → CSV 행 변환. 브라우저와 Node 테스트가 함께 쓰는 순수 함수만 둔다.

export const CSV_HEADER = 't,lat,lon,accuracy,speed,heading\n';
const KNOT_TO_MS = 0.514444;

/** NMEA 체크섬이 맞으면 true. 잘린 줄 · 깨진 줄을 거른다. */
export function checksumOk(line) {
  const star = line.lastIndexOf('*');
  if (line[0] !== '$' || star < 0 || star + 3 > line.length) return false;
  let cs = 0;
  for (let i = 1; i < star; i++) cs ^= line.charCodeAt(i);
  return cs === parseInt(line.slice(star + 1, star + 3), 16);
}

/** 체크섬이 맞는 문장을 [종류(RMC 등), ...필드]로 나눈다. 아니면 null. */
export function splitSentence(line) {
  if (!checksumOk(line)) return null;
  const f = line.slice(1, line.lastIndexOf('*')).split(',');
  f[0] = f[0].slice(2); // 송신기 구분(GN, GP …) 제거
  return f;
}

/** epoch 밀리초 → 소수점 3자리 epoch 초 문자열 (정수 연산으로 float 오차 방지). */
export function formatT(ms) {
  return `${Math.floor(ms / 1000)}.${String(ms % 1000).padStart(3, '0')}`;
}

/** NMEA 도·분(ddmm.mmmm) → 십진수 도. */
function toDegrees(value, hemi) {
  if (!value) return null;
  const dot = value.indexOf('.');
  const deg = Number(value.slice(0, dot - 2)) + Number(value.slice(dot - 2)) / 60;
  return hemi === 'S' || hemi === 'W' ? -deg : deg;
}

/** RMC 시각(hhmmss.ss) + 날짜(ddmmyy) → epoch 밀리초 (UTC). */
function rmcEpochMs(time, date) {
  const ms = Math.round(Number(time.slice(4)) * 1000);
  return Date.UTC(2000 + Number(date.slice(4, 6)), Number(date.slice(2, 4)) - 1, Number(date.slice(0, 2)),
    Number(time.slice(0, 2)), Number(time.slice(2, 4))) + ms;
}

/** RMC 필드 → CSV 행. 위치가 무효(V)이거나 날짜가 없으면 null. */
function rmcRow(f, accuracy) {
  if (f[2] !== 'A' || !f[3] || !f[9]) return null;
  const speed = f[7] === '' ? '' : (Number(f[7]) * KNOT_TO_MS).toFixed(3);
  return [formatT(rmcEpochMs(f[1], f[9])), toDegrees(f[3], f[4]).toFixed(9), toDegrees(f[5], f[6]).toFixed(9),
    accuracy, speed, f[8]].join(',');
}

/** GST 위도·경도 표준편차 → 수평 정확도(DRMS, m). 값이 없으면 빈 칸. */
function gstAccuracy(f) {
  if (f[6] === '' || f[7] === '') return '';
  return Math.hypot(Number(f[6]), Number(f[7])).toFixed(3);
}

/**
 * 같은 시각의 RMC·GST를 모아 한 행으로 만든다.
 * push()는 앞 시각의 묶음이 끝났을 때 그 행을 돌려준다(없으면 null). 기록을 멈출 때 flush()를 부른다.
 */
export class EpochAssembler {
  constructor() {
    this.cur = null;
  }

  push(f) {
    if ((f[0] !== 'RMC' && f[0] !== 'GST') || !f[1]) return null;
    const done = this.cur && this.cur.time !== f[1] ? this.flush() : null;
    this.cur ??= { time: f[1], rmc: null, acc: '' };
    if (f[0] === 'RMC') this.cur.rmc = f;
    else this.cur.acc = gstAccuracy(f);
    return done;
  }

  flush() {
    const c = this.cur;
    this.cur = null;
    return c?.rmc ? rmcRow(c.rmc, c.acc) : null;
  }
}

const QUALITY = { 0: '위치 없음', 1: '일반', 2: 'DGNSS', 4: 'RTK 고정', 5: 'RTK 부동', 6: '추측항법' };

/** GGA 필드 → 화면 표시용 상태. */
export function ggaStatus(f) {
  return { quality: QUALITY[f[6]] ?? f[6], sats: f[7], age: f[13], station: f[14] };
}

/** 브라우저 GeolocationPosition → CSV 행. 값이 없으면(null · NaN) 빈 칸. */
export function phoneRow(pos) {
  const c = pos.coords;
  const opt = (v) => (v == null || Number.isNaN(v) ? '' : String(v));
  return [formatT(Math.round(pos.timestamp)), c.latitude, c.longitude, c.accuracy, opt(c.speed), opt(c.heading)].join(',');
}
