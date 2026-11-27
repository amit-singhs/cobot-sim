/**
 * Robot model: a 6-DOF collaborative arm with the kinematics and limits of a
 * Universal Robots UR5e, fitted with a Robotiq 2F-85 style parallel gripper.
 *
 * All lengths are metres, angles radians, time seconds.
 */
import { DEG } from './math.js';

export var ROBOT_MODEL = {
  id: 'ur5e-2f85',
  name: 'UR5e-class 6-axis cobot',
  manufacturerStyle: 'Universal Robots UR5e kinematics + Robotiq 2F-85 gripper',
  dof: 6,
  reach: 0.85,
  payloadKg: 5.0,
  weightKg: 20.6,
  repeatabilityMm: 0.03,

  // Standard Denavit–Hartenberg parameters (official UR5e values).
  // T_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)
  dh: {
    d: [0.1625, 0, 0, 0.1333, 0.0997, 0.0996],
    a: [0, -0.425, -0.3922, 0, 0, 0],
    alpha: [Math.PI / 2, 0, 0, Math.PI / 2, -Math.PI / 2, 0],
  },

  joints: [
    { index: 0, name: 'base', urName: 'Base', min: -360 * DEG, max: 360 * DEG, maxSpeed: 180 * DEG, maxAccel: 800 * DEG },
    { index: 1, name: 'shoulder', urName: 'Shoulder', min: -360 * DEG, max: 360 * DEG, maxSpeed: 180 * DEG, maxAccel: 800 * DEG },
    { index: 2, name: 'elbow', urName: 'Elbow', min: -360 * DEG, max: 360 * DEG, maxSpeed: 180 * DEG, maxAccel: 800 * DEG },
    { index: 3, name: 'wrist1', urName: 'Wrist 1', min: -360 * DEG, max: 360 * DEG, maxSpeed: 180 * DEG, maxAccel: 800 * DEG },
    { index: 4, name: 'wrist2', urName: 'Wrist 2', min: -360 * DEG, max: 360 * DEG, maxSpeed: 180 * DEG, maxAccel: 800 * DEG },
    { index: 5, name: 'wrist3', urName: 'Wrist 3', min: -360 * DEG, max: 360 * DEG, maxSpeed: 180 * DEG, maxAccel: 800 * DEG },
  ],

  // Controller defaults (same as URScript defaults)
  defaults: {
    movej: { a: 1.4, v: 1.05 },   // rad/s^2, rad/s
    movel: { a: 1.2, v: 0.25 },   // m/s^2, m/s
    maxTcpSpeed: 1.0,             // m/s
    maxTcpAngularSpeed: 3.14,     // rad/s
  },

  // Flange -> TCP (tool centre point between the finger pads)
  tcpOffset: [0, 0, 0.16],

  gripper: {
    model: 'Robotiq 2F-85 style',
    strokeM: 0.085,
    minSpeed: 0.020, // m/s
    maxSpeed: 0.150, // m/s
    minForceN: 20,
    maxForceN: 235,
    padLengthM: 0.038,
    padWidthM: 0.022,
  },

  namedPositions: {
    // joints in degrees
    home: [0, -90, 90, -90, -90, 0],
    zero: [0, 0, 0, 0, 0, 0],
    upright: [0, -90, 0, -90, 0, 0],
    pick_ready: [-30, -110, 105, -85, -90, -30],
    transport: [0, -120, 120, -90, -90, 0],
  },
};

export var TABLE_HEIGHT = 0; // robot base flange sits on the table top (z = 0)
