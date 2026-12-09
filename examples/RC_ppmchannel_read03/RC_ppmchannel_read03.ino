// this code reads value from RC reciever(radiolink R8FM ) from PPM pin (Pin 6 ) & 8ch
// Robotis  OpenRB-150 con
unsigned long int a,b,c;
int ch[10];
int  n=0;

void setup() {
  Serial.begin(9600);
  pinMode(6, INPUT_PULLUP);
  // enabling interrupt at pin 6 = PPM
  attachInterrupt(digitalPinToInterrupt(6), read_me,  FALLING); 
  delay(200);
}

void loop() {
  
  Serial.print(ch[1]);Serial.print("	");
  Serial.print(ch[2]);Serial.print("	");
  Serial.print(ch[3]);Serial.print("	");
  Serial.print(ch[4]); Serial.print("	");
  Serial.print(ch[5]); Serial.print("	");
  Serial.print(ch[6]); Serial.print("	");
  Serial.print(ch[7]); Serial.print("	");
  Serial.print(ch[8]); Serial.println(" ");
  delay(50);
}

void  read_me()  {   //store time value  when pin signal falling 
  a = micros(); 
  c = a-b;           // calculating  time between two peaks, values  1000 ~2000 
  b = a;             // store old-micros  
  if( c > 4000 ){ n = 0; }    //   find start
  ch[n] = c;                  //   storing 9 value in  array  
  n = (n+1)%9;                //    0~8 iter 반복
}
