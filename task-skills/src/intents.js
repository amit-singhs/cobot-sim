/**
 * do_task: turn a plain-English request into one skill call, with simple
 * rules (no LLM needed). Small local models can simply forward the user's
 * sentence here, which makes the common requests reliable.
 */
import { lower } from './util.js';

function clean(text) {
  return lower(text)
    .replace(/[?.!]+$/g, '')
    .replace(/^(hey|hi|ok|okay)[, ]+/, '')
    .replace(/\b(please|kindly|could you|can you|would you|will you|i want you to|i'd like you to|robot|now)\b/g, ' ')
    .replace(/\s+/g, ' ')
    .trim();
}

const NUM = '(-?\\d+(?:\\.\\d+)?)';

/** Returns { skill, args, explain } or throws with examples. */
export function parseRequest(text) {
  const t = clean(text);
  let m;

  if (/^(stop|halt|freeze|emergency stop|abort|cancel)\b/.test(t)) return { skill: 'stop', args: {} };
  if (/^(status|state)$|what are you doing|are you busy|where (are you|is the (arm|gripper))/.test(t)) return { skill: 'status', args: {} };
  if (/^(look|scan)|what (do you see|is on the table|objects)|describe (the )?(scene|table)|list (the )?objects|which objects/.test(t)) return { skill: 'look', args: {} };
  if (/\b(recover|unlock|reset the robot|clear (the )?(protective )?stop|power on)\b/.test(t)) return { skill: 'recover', args: {} };
  if (/\b(wave|say hello|say hi|greet)\b/.test(t)) return { skill: 'gesture', args: { name: 'wave' } };
  if (/\bnod\b/.test(t)) return { skill: 'gesture', args: { name: 'nod' } };
  if (/\bshake (your )?(head|gripper)\b|\bsay no\b/.test(t)) return { skill: 'gesture', args: { name: 'shake' } };
  if ((m = /\bpoint (?:at|to|towards?) (.+)$/.exec(t))) return { skill: 'gesture', args: { name: 'point', object: m[1] } };
  if (/\b(present|show (it|me)|hand (it )?over|give (it|me))\b/.test(t) && !/\bon\b/.test(t)) return { skill: 'gesture', args: { name: 'present' } };
  if (/^(go|move|return|come)( back)?( to( the)?)? home\b|^home$|home position/.test(t)) return { skill: 'move_arm', args: { to: 'home' } };

  if ((m = /\b(?:swap|switch|exchange)(?: the)? (?:positions? of )?(.+?) (?:and|with) (.+)$/.exec(t))) {
    return { skill: 'swap', args: { object_a: m[1], object_b: m[2] } };
  }
  if ((m = /\b(?:stack|pile)(?: up)? (.+?)(?: (?:on|onto|on top of) (.+))?$/.exec(t))) {
    return { skill: 'stack', args: { objects: m[1].replace(/\bon top of each other\b/, ''), base: m[2] || undefined } };
  }
  if ((m = /\b(?:build|make) a (?:tower|stack|pile) (?:with|of|from|using) (.+)$/.exec(t))) {
    return { skill: 'stack', args: { objects: m[1] } };
  }
  if ((m = /\b(?:line up|arrange|align|put|place|lay out|organi[sz]e)(?: all)?(?: the)? (.+?) in a (row|line|column)(?: (?:at|in|on) (?:the )?(.+))?$/.exec(t))) {
    return { skill: 'arrange', args: { objects: m[1], pattern: m[3] ? (m[2] === 'column' ? 'column' : 'row') : (m[2] === 'column' ? 'column' : 'row'), location: m[3] || undefined } };
  }
  if ((m = /\b(?:line up|arrange)(?: all)?(?: the)? (objects|everything|all)\b/.exec(t))) return { skill: 'arrange', args: { objects: 'all', pattern: 'row' } };
  if ((m = /\b(?:rotate|turn|spin|twist)(?: the)? (.+?)(?: by)? (-?\d+(?:\.\d+)?)\s*(?:deg|degrees|°)?(?: (clockwise|counter ?clockwise|anticlockwise))?$/.exec(t))) {
    let deg = parseFloat(m[2]);
    if (m[3] && /^clockwise/.test(m[3])) deg = -Math.abs(deg);
    return { skill: 'rotate_object', args: { object: m[1], degrees: deg } };
  }
  if (/^(pinch|grip and move|pick and place|move it somewhere( else)?( nearby)?|put it somewhere( else)?( nearby)?)$/.test(t)) return { skill: 'gesture_pick_place', args: {} };
  if (/^(open|release|let go|drop)( (the )?(gripper|it|object|claw|hand|fingers))?$/.test(t)) return { skill: 'gripper', args: { action: 'open' } };
  if (/^(close|grip|squeeze)( (the )?(gripper|claw|hand|fingers))?$/.test(t)) return { skill: 'gripper', args: { action: 'close' } };

  // pick X and place/put it on Y
  if ((m = /\b(?:pick|grab|take|lift|get|grasp|hold)(?: up)? (.+?)(?:,| and| then)+ (?:then )?(?:place|put|move|drop|set|stack|bring|carry|take|lay|leave)(?: it| them| that)?(?: down)? (.+)$/.exec(t))) {
    return { skill: 'move_object', args: { object: m[1], destination: m[2] } };
  }
  // move X 10 cm to the left
  if ((m = new RegExp(`\\b(?:move|slide|shift|push|nudge)(?: the)? (.+?) (?:by )?${NUM}\\s*(cm|mm|m)?(?: to(?: the)?| towards?(?: the)?)? (left|right|front|forward|back|backward|backwards)\\b`).exec(t))) {
    let d = parseFloat(m[2]);
    if (m[3] === 'mm') d /= 10; else if (m[3] === 'm') d *= 100;
    return { skill: 'move_object', args: { object: m[1], direction: m[4], distance_cm: d } };
  }
  // move the arm / gripper up 10 cm
  if ((m = new RegExp(`\\b(?:move|go|raise|lower|lift)(?: (?:the )?(?:arm|gripper|hand|tool|yourself))?(?: ${NUM}\\s*(cm|mm)?)? (up|down|left|right|forward|front|back|backward)(?: (?:by )?${NUM}\\s*(cm|mm)?)?$`).exec(t))) {
    const v = m[1] || m[4];
    let d = v ? parseFloat(v) : 10;
    if ((m[2] || m[5]) === 'mm') d /= 10;
    return { skill: 'move_arm', args: { direction: m[3], distance_cm: d } };
  }
  if ((m = /\b(?:move|go)(?: the)? (?:arm|gripper|hand|tool) (?:to|over|above) (.+)$/.exec(t))) return { skill: 'move_arm', args: { to: m[1] } };
  // move/put/place/bring X to/on Y
  if ((m = /\b(?:move|put|place|bring|carry|transfer|set|drop|stack|take|relocate)(?: the)? (.+?) ((?:onto|on top of|on|to|into|in|over|at|next to|beside|near|left of|right of|in front of|behind)\b.*)$/.exec(t))) {
    return { skill: 'move_object', args: { object: m[1], destination: m[2] } };
  }
  if ((m = /\b(?:place|put|set|drop|lay)(?: (?:it|that|this|the object))?(?: down)?(?: (?:on|onto|at|to|in))? (.+)$/.exec(t))) return { skill: 'place', args: { destination: m[1] } };
  if ((m = /\b(?:pick|grab|take|lift|get|grasp|hold)(?: up)? (.+)$/.exec(t))) return { skill: 'pick', args: { object: m[1] } };

  throw new Error('I could not map that request to a robot skill. Try e.g. "pick the gray cylinder and place it on the orange cube", ' +
    '"stack cube-1 on cube-2", "swap the teal cube and the orange cube", "move the cylinder 10 cm left", "rotate the teal cube 45", ' +
    '"line up all objects in a row", "move the arm up 5 cm", "wave", "go home", "look".');
}
