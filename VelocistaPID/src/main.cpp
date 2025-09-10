#include <Arduino.h>
#include <QTRSensors.h>

//Mootor A
const int  PWMA  = 10;
const int  AIN1   = 8;
const int  AIN2   = 9;
//Motor B
const int  PWMB  = 3;
const int  BIN1  = 5;
const int  BIN2  = 4;
//standby
const int  PINSTDBY  = 6;

//Sensor QTR
QTRSensors qtr;
const uint8_t SensorCount = 8;
uint16_t sensorValues[SensorCount];

//PID Variables
const int vmin = 80; //minimum speed
const int vmax = 150; //maximum speed
const float Kp = 0.015;
const float Ki = 0.0003;
const float Kd = 0.2;
const float kv = 0.07; //velocity constant
int p,d,u,vbase;
long i = 0; // integral
int p_old = 0;
void drive(int L, int R);
void setup() {
  Serial.begin(9600);
  //Configurar pines de motores como salida
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PINSTDBY, OUTPUT);
  digitalWrite(PINSTDBY, HIGH); //activar motor driver
  //Configurar sensores QTR
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A7, A6, A5, A4, A3, A2, A1, A0}, SensorCount);
  p_old=0;
  i=0;
}

void loop() {
  qtr.read(sensorValues);//leer sensores

  //Calcular error proporcional (ponderado)
  p=-7*sensorValues[0]-5*sensorValues[1]-3*sensorValues[2]-1*sensorValues[3]
  +1*sensorValues[4]+3*sensorValues[5]+5*sensorValues[6]+7*sensorValues[7];

  i += p;
  i = constrain(i, -10000, 10000); // Limita el término integral
  d=p-p_old; //Calcular error derivativo
  p_old=p;
  
  if((p*i)<0) i=0; //anti-windup
  u=Kp*p+Ki*i+Kd*d; //Calcular salida PID
  vbase=vmin+(vmax-vmin)*exp(-kv*abs(Kp*p)); //Calcular velocidad base
  drive(vbase+u, vbase-u); //ajustar velocidad de ruedas
}
void drive(int L, int R){
  L=constrain(L, -255, 255);
  R=constrain(R, -255, 255);
  //Motor A
  digitalWrite(AIN1, L<0);
  digitalWrite(AIN2, L>=0);
  analogWrite(PWMA, abs(L));
  //Motor B
  digitalWrite(BIN1, R<0);
  digitalWrite(BIN2, R>=0);
  analogWrite(PWMB, abs(R));
}