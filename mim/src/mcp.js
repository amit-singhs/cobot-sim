/**
 * MCP server built with mimik's @mimik/mcp-kit.
 *
 * Every command of the simulator's command layer becomes an MCP tool. The
 * tool handlers run against the robot state of the current request (loaded
 * from / saved to mimOE storage by app.js).
 *
 * Schemas are given to mcp-kit in its "pure JSON Schema" form. (In mcp-kit
 * 1.1.1 the zod-like helpers mark every top-level field as required and drop
 * enums/defaults, so JSON Schema is the reliable way to publish optional
 * parameters, enums and defaults to the LLM.)
 */
import { McpServer } from '@mimik/mcp-kit';
import { COMMANDS } from '../../core/src/index.js';

export var SERVER_INFO = { name: 'cobot-sim', version: '1.0.0' };
export var OBSERVE_SERVER_INFO = { name: 'cobot-sim-observe', version: '1.0.0' };

function propSchema(spec) {
  var s = { type: spec.type || 'string' };
  if (spec.type === 'array') {
    s.items = { type: spec.items || 'number' };
    if (spec.items === 'number') { s.minItems = 6; s.maxItems = 6; }
  }
  if (spec.enum) s.enum = spec.enum.slice();
  if (spec.default !== undefined) s.default = spec.default;
  if (spec.description) s.description = spec.description;
  return s;
}

export function jsonSchemaFor(params) {
  var schema = { type: 'object', properties: {}, required: [] };
  var keys = Object.keys(params || {});
  for (var i = 0; i < keys.length; i++) {
    var spec = params[keys[i]];
    schema.properties[keys[i]] = propSchema(spec);
    if (!spec.optional && spec.default === undefined) schema.required.push(keys[i]);
  }
  return schema;
}

/** Commands that never move the arm or change the simulator (safe to give to observers). */
export function readOnlyCommandNames() {
  return Object.keys(COMMANDS).filter(function (name) { return !COMMANDS[name].mutates; });
}

/**
 * @param invoke  function(commandName, args) -> Promise<result object>; rejects on error
 * @param options { readOnly: true } → only the read-only commands are published
 *                (the "observe" door used by monitoring agents such as a phone)
 */
export function createMcpServer(invoke, options) {
  var readOnly = !!(options && options.readOnly);
  var server = new McpServer(readOnly ? OBSERVE_SERVER_INFO : SERVER_INFO);
  var names = readOnly ? readOnlyCommandNames() : Object.keys(COMMANDS);
  names.forEach(function (name) {
    var cmd = COMMANDS[name];
    server.tool(name, cmd.description, jsonSchemaFor(cmd.params), function (args) {
      return invoke(name, args || {}).then(function (result) {
        return { content: [{ type: 'text', text: JSON.stringify(result, null, 2) }] };
      }, function (err) {
        return { content: [{ type: 'text', text: 'Error: ' + (err && err.message ? err.message : String(err)) }], isError: true };
      });
    });
  });
  return server;
}
