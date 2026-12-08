/**
 * Plain-language colour names for hex colours, and colour words people use.
 */

const WORDS = {
  red: 'red', crimson: 'red', scarlet: 'red', maroon: 'red',
  orange: 'orange', amber: 'orange',
  yellow: 'yellow', gold: 'yellow', golden: 'yellow',
  green: 'green', lime: 'green', olive: 'green',
  teal: 'teal', turquoise: 'teal', cyan: 'teal', aqua: 'teal', 'blue-green': 'teal', bluegreen: 'teal',
  blue: 'blue', navy: 'blue', azure: 'blue',
  purple: 'purple', violet: 'purple', lilac: 'purple', indigo: 'purple',
  pink: 'pink', magenta: 'pink', fuchsia: 'pink', rose: 'pink',
  brown: 'brown', tan: 'brown', beige: 'brown', wooden: 'brown', wood: 'brown',
  white: 'white', ivory: 'white', cream: 'white',
  gray: 'gray', grey: 'gray', silver: 'gray', metal: 'gray', metallic: 'gray',
  black: 'black', dark: 'black',
};

/** Colours that people often swap for each other (score them as a partial match). */
const NEAR = {
  gray: ['white', 'black'], white: ['gray'], black: ['gray'],
  teal: ['green', 'blue'], green: ['teal'], blue: ['teal', 'purple'],
  orange: ['red', 'yellow', 'brown'], red: ['orange', 'pink'], yellow: ['orange'],
  pink: ['red', 'purple'], purple: ['pink', 'blue'], brown: ['orange'],
};

export function colorWord(word) {
  return WORDS[String(word).toLowerCase()] || null;
}

export function colorsNear(a, b) {
  if (!a || !b) return false;
  return a === b || (NEAR[a] || []).indexOf(b) >= 0;
}

export function hexToRgb(hex) {
  const h = String(hex || '').replace('#', '');
  if (!/^[0-9a-f]{6}$/i.test(h)) return null;
  return [parseInt(h.slice(0, 2), 16) / 255, parseInt(h.slice(2, 4), 16) / 255, parseInt(h.slice(4, 6), 16) / 255];
}

/** Basic colour name of a hex value (what a person would call it). */
export function colorName(hex) {
  const rgb = hexToRgb(hex);
  if (!rgb) return null;
  const [r, g, b] = rgb;
  const max = Math.max(r, g, b), min = Math.min(r, g, b);
  const l = (max + min) / 2;
  const d = max - min;
  const s = d === 0 ? 0 : d / (1 - Math.abs(2 * l - 1));
  if (s < 0.15 || d < 0.08) {
    if (l > 0.88) return 'white';
    if (l < 0.15) return 'black';
    return 'gray';
  }
  let h;
  if (max === r) h = ((g - b) / d) % 6;
  else if (max === g) h = (b - r) / d + 2;
  else h = (r - g) / d + 4;
  h *= 60;
  if (h < 0) h += 360;
  if (l < 0.3 && h > 15 && h < 50) return 'brown';
  if (h < 12 || h >= 340) return 'red';
  if (h < 40) return 'orange';
  if (h < 68) return 'yellow';
  if (h < 160) return 'green';
  if (h < 200) return 'teal';
  if (h < 255) return 'blue';
  if (h < 290) return 'purple';
  return 'pink';
}
