/* navigation.ino
*  Drive up to the block with the ultrasonic sensor. The handout puts it
*  straight ahead, so no turns. The robot looks twice: from the start, and
*  again close up, because a long drive ends a few mm off. Each look is
*  printed, so a run shows where the robot thought the block was.
*
*  @team AA Team 2
*/

const float BLOCK_GAP_CM = 0.5;      // [cm] left between block and backrest, so the backrest comes down behind it
const float RELOOK_CM = 12.0;        // [cm] far blocks: stop this far short and look again
const float DRIVE_COAST_CM = 1.5;    // [cm] full speed drives roll this far past the target (Milestone 2)


/* Drive straight up to the block until its near face is just in front of
*  where the backrest will come down.
*
*  @return TASK_DONE, or NO_BLOCK if nothing is within MAX_RANGE_CM
*/
int approachBlock() {
  float stop_cm = SONAR_TO_BACKREST_CM + BLOCK_GAP_CM;
  printRange("APPROACH stop target", stop_cm);
  float range_cm = rangeCm();
  printRange("APPROACH look 1", range_cm);
  if (range_cm < 0 || range_cm > MAX_RANGE_CM) {
    return NO_BLOCK;
  }
  if (range_cm > stop_cm + RELOOK_CM) {
    driveDistance(range_cm - stop_cm - RELOOK_CM - DRIVE_COAST_CM, DRIVE_SPEED);
    range_cm = rangeCm();
    printRange("APPROACH look 2", range_cm);
    if (range_cm < 0) {
      return NO_BLOCK;
    }
  }
  driveDistance(range_cm - stop_cm, CREEP_SPEED);
  printRange("APPROACH stopped at", rangeCm());
  return TASK_DONE;
}