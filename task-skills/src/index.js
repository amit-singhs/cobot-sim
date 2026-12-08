/**
 * mimOE entry point of the task-skills mim. mimOE calls the exported function
 * once per HTTP request with (context, req, res). The local runner in
 * dev/server.js loads this same file.
 */
import { handle } from './app.js';

/* global mimikModule */
mimikModule.exports = function (context, req, res) {
  handle(context, req, res);
};
