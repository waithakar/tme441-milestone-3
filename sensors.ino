/* sensors.ino
*  HC-SR04 ultrasonic sensor (finds the block) and the HuskyLens, used only
*  to show that a lifted block leaves the camera's view clear (handout spec).
*
*  @team AA Team 2 (ranging from Matthew Ford's starter, rangeToTarget)
*/

const int TRIGGER_US = 10;                   // [us] trigger pulse (HC-SR04 datasheet: at least 10)
const unsigned long ECHO_TIMEOUT_US = 6000;  // [us] about 1 m out and back; later = nothing in range
const float ECHO_US_PER_CM = 58.0;           // [us per cm] out and back (starter)
const int PINGS = 5;                         // the median of 5 throws out a stray echo
const int PING_GAP_MS = 60;                  // [ms] let the last ping's echoes die (datasheet: 60 ms cycle)


void initSensors() {
  pinMode(SONAR_TRIG_PIN, OUTPUT);
  pinMode(SONAR_ECHO_PIN, INPUT);
  if (!cam.begin(Serial3)) {
    Serial.println(F("HuskyLens not found: the tasks do not need it, the c command does"));
    return;
  }
  cam.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
}


/* Range to whatever is straight ahead: the median of PINGS pings.
*
*  @return range from the sensor face [cm], -1 if most pings heard nothing
*/
float rangeCm() {
  float pings_cm[PINGS];
  for (int ping = 0; ping < PINGS; ping++) {
    digitalWrite(SONAR_TRIG_PIN, HIGH);
    delayMicroseconds(TRIGGER_US);
    digitalWrite(SONAR_TRIG_PIN, LOW);
    unsigned long echo_us = pulseIn(SONAR_ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
    float range_cm = (echo_us == 0) ? -1 : echo_us / ECHO_US_PER_CM;
    int slot = ping;                                   // insert in order, smallest first
    while (slot > 0 && pings_cm[slot - 1] > range_cm) {
      pings_cm[slot] = pings_cm[slot - 1];
      slot--;
    }
    pings_cm[slot] = range_cm;
    delay(PING_GAP_MS);
  }
  return pings_cm[PINGS / 2];   // a -1 sorts first, so the middle is -1 only if most pings failed
}


void printRange(const char label[], float range_cm) {
  Serial.print(label);
  Serial.print(F(": cm "));
  Serial.println(range_cm, 1);
}


/* Print every tag the camera sees, one TAG line each. Run it with the block
*  held up and a tag in front of the robot: if the tag shows, the view is clear. */
void printTagsInView() {
  if (!cam.request()) {
    Serial.println(F("CAMERA no reply"));
    return;
  }
  int tags_seen = 0;
  while (cam.available()) {
    HUSKYLENSResult tag = cam.read();
    tags_seen++;
    Serial.print(F("TAG id "));
    Serial.print(tag.ID);
    Serial.print(F(", x "));
    Serial.print(tag.xCenter);
    Serial.print(F(", y "));
    Serial.println(tag.yCenter);
  }
  Serial.print(F("CAMERA tags in view: "));
  Serial.println(tags_seen);
}