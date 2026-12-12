#include "MotionSensor.h"
#include "Config.h"
#include <math.h>
bool MotionSensor::begin() {
  Wire.begin(Config::IMU_SDA,Config::IMU_SCL);
  Wire.setClock(50000); // z uwagi na wczesniejsze NACK
  bnoReady_=bno_.begin();
  if(bnoReady_) bno_.setExtCrystalUse(true);
  bmpReady_=bmp_.begin(Config::BMP_ADDR, 0x58);
  return bnoReady_ && bmpReady_;
}
bool MotionSensor::zeroOrientation() {
  if(!bnoReady_) return false;
  imu::Quaternion q=bno_.getQuat();
  float n=sqrtf(q.w()*q.w()+q.x()*q.x()+q.y()*q.y()+q.z()*q.z());
  if(!isfinite(n) || n<0.5f || n>1.5f) return false;
  refW_=q.w()/n; refX_=q.x()/n; refY_=q.y()/n; refZ_=q.z()/n;
  referenceReady_=true;
  return true;
}
void MotionSensor::read(SensorPacket& p) {
  if (bnoReady_) {
    auto a=bno_.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
    auto g=bno_.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    auto m=bno_.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
    imu::Quaternion q=bno_.getQuat();
    float an=sqrtf(a.x()*a.x()+a.y()*a.y()+a.z()*a.z());
    float qn=sqrtf(q.w()*q.w()+q.x()*q.x()+q.y()*q.y()+q.z()*q.z());
    if (isfinite(an)&&an>0.2f&&an<150.0f&&isfinite(qn)&&qn>0.5f&&qn<1.5f &&
        isfinite(g.x())&&isfinite(g.y())&&isfinite(g.z())&&
        isfinite(m.x())&&isfinite(m.y())&&isfinite(m.z())) {
      p.ax=a.x();p.ay=a.y();p.az=a.z();
      p.gx=g.x();p.gy=g.y();p.gz=g.z();
      p.mx=m.x();p.my=m.y();p.mz=m.z();
      p.qw=q.w();p.qx=q.x();p.qy=q.y();p.qz=q.z();
      if(referenceReady_) {
        // conj(q_ref) * q, przyjmujemy kwaternion jednostkowy
        float w=q.w()/qn,x=q.x()/qn,y=q.y()/qn,z=q.z()/qn;
        p.relQw=refW_*w+refX_*x+refY_*y+refZ_*z;
        p.relQx=refW_*x-refX_*w-refY_*z+refZ_*y;
        p.relQy=refW_*y+refX_*z-refY_*w-refZ_*x;
        p.relQz=refW_*z-refX_*y+refY_*x-refZ_*w;
      }
      p.flags|=PacketFlags::IMU_OK;
    }
  }
  if(bmpReady_) {
    float t=bmp_.readTemperature(), pressure=bmp_.readPressure();
    if(isfinite(t)&&t>-40&&t<85&&isfinite(pressure)&&pressure>30000&&pressure<120000) {
      p.temperatureC=t; p.pressurePa=pressure;
      p.flags|=PacketFlags::BARO_OK;
    }
  }
}
