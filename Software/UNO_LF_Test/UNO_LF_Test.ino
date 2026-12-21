void setup() {
  Serial.begin(9600);
  
  pinMode(6, OUTPUT);
  pinMode(A0, INPUT);
  pinMode(A1, INPUT);
  pinMode(A4, INPUT);
}

void loop() {
  // Use int instead of uint8_t because analogRead goes up to 1023
  int val_off_0 = analogRead(A0);
  int val_off_1 = analogRead(A1);
  int val_off_4 = analogRead(A4);

  analogWrite(6, 255);
  delay(5); // Give the phototransistors 1ms to react to the light

  int val_on_0 = analogRead(A0);
  int val_on_1 = analogRead(A1);
  int val_on_4 = analogRead(A4);

  analogWrite(6, 0);

  int val_0 = val_off_0 - val_on_0;
  int val_1 = val_off_1 - val_on_1;
  int val_4 = val_off_4 - val_on_4;

  // Format the output string with fixed-width variables
  char buffer[64];
  
  // %4d tells the Arduino to pad the integer to exactly 4 characters wide
  sprintf(buffer, "left: %4d | middle: %4d | right: %4d", val_1, val_4, val_0);
  
  Serial.println(buffer);
  
  delay(50); // Optional: slows down the serial monitor to make it readable
}