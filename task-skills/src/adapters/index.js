import { CobotSimAdapter } from './cobot-sim.js';
import { UrAdapter } from './ur.js';

export const ADAPTERS = {
  'cobot-sim': CobotSimAdapter,
  ur: UrAdapter,
};

export function createAdapter(name, client, cfg) {
  const A = ADAPTERS[name];
  if (!A) throw new Error(`Unknown robot adapter "${name}". Available: ${Object.keys(ADAPTERS).join(', ')}`);
  return new A(client, cfg);
}
