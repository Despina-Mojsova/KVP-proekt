// Компензација на сеизмички влијанија врз мост со примена на ПД управувач
// Систем за активна контрола на вибрации кој користи акцелерометар
// (ADXL345) за мерење на забрзување на конструкцијата и PD контролер
// за управување со мотор-актуатор кој создава спротивна сила,
// со цел намалување на амплитудата на осцилации при земјотрес.


#include <Wire.h>          // I2C комуникација со сензорот
#include <PID_v1.h>        // PID библиотека за контролен алгоритам

#define ADXL345 0x53       // I2C адреса на ADXL345 акцелерометар

//    Пинови на моторот
// Пинови за управување со H-bridge драјверот на моторот (актуатор)
const int ENA = 9;         // PWM контрола на брзина/сила
const int motor1pin1 = 2;  // Насока 1
const int motor1pin2 = 3;  // Насока 2

//    Дефинирање на почетни вредосни, и посакувана вредност на ПД управувачот
double input = 0;          // Влез во управувачот (мерено забрзување)
double output = 0;         // Излез од управувачот 
double setpoint = 0.042;   // Референтна (посакувана) вредност

//  
// Пропорционален и диференцијален дел за придушување на вибрации
double Kp = 35.0;  // Пропорционален дел
double Ki = 0.0;   // Нема интегрален дел (контраефективен за разгледуваниот систем)
double Kd = 5.0;   // Диференцијален дел

// Креирање на PID објект
PID myPID(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

//    Moving avarige филтер 
#define N 5               // Големина на moving average бафер
float axBuf[N];           // Бафер за измазнување на сигнал
int bufIndex = 0;         // Индекс во баферот

const int maxSafePWM = 120;    // Максимална дозволен PWM (безбедност)
const int minPWM = 40;         // Минимален PWM
const float deadZone = 0.01;   // Мртва зона околу референтна вредност

//    Калманов филтер 
// Служи  за намалување на шум од сензорот
class KalmanFilter {
public:
  KalmanFilter() { Q = 0.005; R = 0.02; P = 1; X = 0; }
  float update(float measurement) {
    P = P + Q;
    float K = P / (P + R);
    X = X + K * (measurement - X);
    P = (1 - K) * P;
    return X;
  }
private:
  float Q, R, P, X;
};

// Филтри по оски
KalmanFilter kfX, kfY, kfZ;

void setup() {
  Serial.begin(115200);   // Сериска комуникација за мониторинг
  Wire.begin();           // Старт на I2C

  pinMode(ENA, OUTPUT);
  pinMode(motor1pin1, OUTPUT);
  pinMode(motor1pin2, OUTPUT);

  configureADXL345();     // Активирање на акцелерометар

  myPID.SetMode(AUTOMATIC);
  myPID.SetSampleTime(10); // фреквенција на земање примероци-  100 Hz
  myPID.SetOutputLimits(-maxSafePWM, maxSafePWM); 

  // Иницијализација на баферот со референтна вредност
  for (int i = 0; i < N; i++) axBuf[i] = setpoint;

  Serial.println("Time(ms),AX,PID_Output,Motor_PWM");
}

void loop() {
  int16_t rx, ry, rz;
  readADXL(rx, ry, rz);  // Читање

  // Калманов филтер- филтрирање
  float ax = kfX.update(rx / 256.0);
  float ay = kfY.update(ry / 256.0);
  float az = kfZ.update(rz / 256.0);

  //    Movig avarige- филтрирање
  axBuf[bufIndex] = ax;
  bufIndex = (bufIndex + 1) % N;

  float avgX = 0;
  for (int i = 0; i < N; i++) avgX += axBuf[i];
  avgX /= N;

  input = avgX;  // Филтриран сигнал 

  // ПД управувач
  myPID.Compute(); // Пресметка на управувачкиот сигнал

  // 
  if (abs(input - setpoint) < deadZone) {
    stopMotor();         // Нема потреба од корекција
  } else {
    smoothDrive(output); // Активна компензација
  }

  // Принтање на податоците
  Serial.print(millis()); Serial.print(",");
  Serial.print(input,4); Serial.print(",");
  Serial.print(output,4); Serial.print(",");
  Serial.println(abs(output));
}

//
// Управување со насока и јачина на актуаторот
void smoothDrive(double pwm) {
  int pwmVal = (int)abs(pwm);
  if (pwmVal < minPWM) { stopMotor(); return; }

  if (pwm > 0) {
    digitalWrite(motor1pin1,HIGH);
    digitalWrite(motor1pin2,LOW);
  } else {
    digitalWrite(motor1pin1,LOW);
    digitalWrite(motor1pin2,HIGH);
  }

  analogWrite(ENA, min(pwmVal,maxSafePWM));
}

// Стоп на актуаторот
void stopMotor() {
  analogWrite(ENA,0);
  digitalWrite(motor1pin1,LOW);
  digitalWrite(motor1pin2,LOW);
}

// ------------------ ADXL345 ------------------
// Активирање на мерење
void configureADXL345() {
  Wire.beginTransmission(ADXL345);
  Wire.write(0x2D);
  Wire.write(8);
  Wire.endTransmission();
}

// Читање на X,Y,Z забрзувања
void readADXL(int16_t &x,int16_t &y,int16_t &z) {
  Wire.beginTransmission(ADXL345);
  Wire.write(0x32);
  Wire.endTransmission(false);
  Wire.requestFrom(ADXL345,6,true);
  x = Wire.read() | (Wire.read() << 8);
  y = Wire.read() | (Wire.read() << 8);
  z = Wire.read() | (Wire.read() << 8);
}
