// maze-recipe.js - "Maze runner recipe": how to use the trained straight-line PID inside a simple maze loop.
// Text only (AI prompt section + a commented example at the end of the generated sketch): nothing here runs.
const robotWidthMm = (r) => Math.max(r.body.width_mm, r.wheels.track_mm + r.wheels.width_mm);

const r3 = (x) => Math.round(x * 1000) / 1000;
/** numbers for this robot: cell size, front stop distance, ticks per cell, ticks per 90 deg turn */
export function mazeNumbers(robot) {
  const w = robotWidthMm(robot), cell_mm = Math.round((w + 20 + 120) / 10) * 10;   // narrowest corridor + 120 mm (as in training)
  const tpr = robot.wheels.ticks_per_rev || 0, mpt = tpr ? Math.PI * robot.wheels.diameter_mm / 1000 / tpr : 0;
  const track = (robot.wheels.track_effective_mm || robot.wheels.track_mm) / 1000;
  const fi = robot.sensors.reduce((b, s, i) => (Math.abs(s.angle_deg) < Math.abs(robot.sensors[b].angle_deg) ? i : b), 0);
  return {
    cell_mm, front: fi, hasFront: Math.abs(robot.sensors[fi].angle_deg) <= 20,
    stop_m: r3(Math.max(0.03, cell_mm / 2000 - Math.max(0, robot.sensors[fi].x_mm - robot.body.front_mm) / 1000 - robot.body.front_mm / 1000 + w / 2000)),
    cell_ticks: mpt ? Math.round(cell_mm / 1000 / mpt) : 0,
    turn_ticks: mpt ? Math.round(Math.PI / 2 * track / 2 / mpt) : 0,
    open_m: r3(cell_mm / 1000 * 0.9),
  };
}

export function recipeLines(robot) {
  const n = mazeNumbers(robot);
  return [
    `1. Drive straight with the trained PID (section D / runPid()) at the cruise speed.`,
    n.hasFront ? `2. Every step, check the front sensor (index ${n.front}). When it reads less than STOP_FRONT_M = ${n.stop_m} m, stop: the robot is about in the middle of the cell, facing a wall.` : '2. This robot has NO front-looking sensor: it cannot see the wall ahead. Add one (angle 0), or stop after a counted number of cells (encoders, step 3).',
    `3. Count encoder ticks while driving: one cell = about CELL_TICKS = ${n.cell_ticks || '(measure CAL TICKS first)'} ticks (cell ${n.cell_mm} mm, change it to your maze).`,
    `4. A side sensor reading more than OPEN_M = ${n.open_m} m means an opening on that side. The PID was trained to drive straight past openings; use them only to choose where to turn.`,
    `5. Turn 90° on the spot with the encoders: one wheel forward, the other back, about TURN_TICKS = ${n.turn_ticks || '(measure first)'} ticks each (from the measured track width). Check it with CAL SPIN and correct it.`,
    `6. Reset the PID (integral and previous error = 0) after every turn, then go back to 1.`,
  ];
}

/** commented example for the end of the generated sketch */
export function recipeComment(robot) {
  const n = mazeNumbers(robot);
  return [
    '/* ======================= MAZE RUNNER RECIPE (example, not compiled) =======================',
    ' * The trained PID only drives straight between walls. A simple maze loop around it:',
    ...recipeLines(robot).map((l) => ' *   ' + l),
    ' *',
    ` *   const float STOP_FRONT_M = ${n.stop_m}f, OPEN_M = ${n.open_m}f;`,
    ` *   const long CELL_TICKS = ${n.cell_ticks}, TURN_TICKS = ${n.turn_ticks};`,
    ' *   enum { STRAIGHT, TURN } mode = STRAIGHT;',
    ' *   void mazeStep() {                       // call from loop() after the sensors are read',
    ' *     if (mode == STRAIGHT) {',
    ` *       if (dist[${n.front}] < STOP_FRONT_M) { stopMotors(); pickTurn(); mode = TURN; resetTicks(); }`,
    ' *       else runPid();                        // the trained gains, constant cruise speed',
    ' *     } else if (abs(ticksL()) >= TURN_TICKS && abs(ticksR()) >= TURN_TICKS) {',
    ' *       stopMotors(); resetPid(); mode = STRAIGHT;',
    ' *     }',
    ' *   }',
    ' *   pickTurn(): left if the left side is open, else right if open, else turn around (two turns).',
    ' * Names (dist, runPid, ticksL ...) are placeholders: map them to the functions in this sketch.',
    ' * ========================================================================================= */',
  ].join('\n');
}
