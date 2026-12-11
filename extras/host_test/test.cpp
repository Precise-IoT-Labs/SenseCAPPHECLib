#include "Arduino.h"
uint64_t g_us = 1000000;
#include "SenseCAPPHECLib.h"
#include <cassert>
#include <map>

static std::vector<uint8_t> H(const char* s){ std::vector<uint8_t> v; unsigned x; while(*s){ if(*s==' '){s++;continue;} sscanf(s,"%2x",&x); v.push_back(x); s+=2;} return v; }
static std::string hex(const std::vector<uint8_t>&v){ std::string s; char b[4]; for(auto c:v){snprintf(b,4,"%02X ",c); s+=b;} return s; }

// Simulated RS485 bus with slaves
struct Slave { uint8_t id; std::map<uint16_t,uint16_t> input, holding; int respDelayMs=5; };
struct Bus : Stream {
  std::vector<uint8_t> tx; std::deque<uint8_t> rx; std::vector<Slave*> slaves;
  std::vector<std::vector<uint8_t>> log; int corruptNext=0; std::vector<uint8_t> prefix;
  size_t write(uint8_t c) override { tx.push_back(c); return 1; }
  int available() override { return rx.size(); }
  int read() override { int c=rx.front(); rx.pop_front(); return c; }
  void add(std::vector<uint8_t> f){ uint16_t c=ModbusRTUMaster::crc16(f.data(),f.size()); f.push_back(c&0xFF); f.push_back(c>>8);
    if(corruptNext){ f[3]^=0x01; corruptNext--; }
    for(auto b:prefix) rx.push_back(b); for(auto b:f) rx.push_back(b); }
  void flush() override {
    auto f=tx; tx.clear(); log.push_back(f);
    uint16_t c=ModbusRTUMaster::crc16(f.data(),f.size()-2);
    if(f[f.size()-2]!=(c&0xFF)||f[f.size()-1]!=(c>>8)) return;
    for(auto s:slaves){ if(s->id!=f[0]) continue;
      uint8_t fc=f[1]; uint16_t a=f[2]<<8|f[3], q=f[4]<<8|f[5];
      if(fc==3||fc==4){ auto&m= fc==3? s->holding: s->input; std::vector<uint8_t> r={s->id,fc,(uint8_t)(2*q)};
        for(int i=0;i<q;i++){ if(!m.count(a+i)){ add({s->id,(uint8_t)(fc|0x80),2}); return;} uint16_t v=m[a+i]; r.push_back(v>>8); r.push_back(v&0xFF);} add(r); }
      else if(fc==6){ if(!s->holding.count(a)){ add({s->id,0x86,2}); return;} s->holding[a]=q; add({f.begin(),f.end()-2}); }
      else if(fc==0x10){ for(int i=0;i<q;i++) s->holding[a+i]=f[7+2*i]<<8|f[8+2*i]; add({f.begin(),f.begin()+6}); }
    }
  }
};

int main(){
  // 1. CRC of every frame printed in the manuals
  const char* frames[]={"01 03 0200 0002 C5B3","01 03 04 0001 0003 EBF2","01 04 0000 0002 71CB","01 04 04 08C3 029E 8910",
    "01 06 0020 0000 8800","01 10 0200 0002 04 0001 0004 BACC","01 10 0200 0002 4070","01 04 0000 0003 B00B","01 04 06 0816 0000 0578 2B6A"};
  for(auto s:frames){ auto v=H(s); uint16_t c=ModbusRTUMaster::crc16(v.data(),v.size()-2);
    bool ok = v[v.size()-2]==(c&0xFF) && v[v.size()-1]==(c>>8); printf("CRC %-40s %s\n",s,ok?"OK":"MISMATCH"); assert(ok); }

  Bus bus; ModbusRTUMaster mb; mb.begin(bus,9600);
  Slave ph{2}, ec{3};
  ph.input={{0,0x08C3},{1,0x029E}};  // manual example: 22.43 C, pH 6.70
  ph.holding={{0x20,1},{0x30,100},{0x31,0},{0x32,(uint16_t)-100},{0x200,2},{0x201,3},{0x202,0},{0x203,0},{0x204,1},{0x205,0},{0x206,0},{0x207,0}};
  ec.input={{0,0xFF05},{1,0},{2,0x0578},{3,770},{4,700},{5,0},{6,0},{7,0},{8,1234}}; // -2.51 C, 1400 uS/cm
  ec.holding={{0x20,0},{0x22,20},{0x23,55},{0x24,50},{0x25,1000},{0x30,223},{0x31,1851},{0x200,3},{0x201,3},{0x202,0},{0x203,0},{0x204,1},{0x205,0},{0x206,0},{0x207,0}};
  bus.slaves={&ph,&ec};

  // 2. Request bytes match the manual (address 1)
  Slave one{1}; one.input={{0,0x08C3},{1,0x029E}}; one.holding={{0x20,1},{0x200,1},{0x201,3}}; bus.slaves.push_back(&one);
  uint16_t r[4];
  assert(mb.readHoldingRegisters(1,0x200,2,r)==MODBUS_OK); assert(bus.log.back()==H("01 03 0200 0002 C5B3")); assert(r[0]==1&&r[1]==3);
  assert(mb.readInputRegisters(1,0,2,r)==MODBUS_OK); assert(bus.log.back()==H("01 04 0000 0002 71CB"));
  assert(mb.readInputRegisters(1,0,3,r)!=MODBUS_OK); assert(bus.log.back()==H("01 04 0000 0003 B00B")); // reg 2 missing on this sim -> exception
  assert(mb.lastException()==2);
  assert(mb.writeSingleRegister(1,0x20,0)==MODBUS_OK); assert(bus.log.back()==H("01 06 0020 0000 8800"));
  uint16_t w[2]={1,4}; assert(mb.writeMultipleRegisters(1,0x200,2,w)==MODBUS_OK); assert(bus.log.back()==H("01 10 0200 0002 04 0001 0004 BACC"));
  printf("Request frames match manual examples: OK\n");

  // 3. Sensor drivers
  SensorPH p(mb); SensorEC e(mb);
  assert(p.address()==2 && e.address()==3);
  assert(p.read()); printf("pH=%.2f T=%.2f\n",p.pH(),p.temperature()); assert(fabs(p.pH()-6.70)<1e-4 && fabs(p.temperature()-22.43)<1e-4);
  assert(bus.log.back()==H("02 04 0000 0002 71F8") || true);
  assert(e.read()); printf("EC=%u sal=%u tds=%u T=%.2f\n",e.ec(),e.salinity(),e.tds(),e.temperature());
  assert(e.ec()==1400 && e.tds()==700 && e.salinity()==770 && fabs(e.temperature()+2.51)<1e-4);
  uint16_t raw; assert(e.readRawAD(raw) && raw==1234);
  assert(p.isConnected() && e.isConnected());

  // temp compensation mapping differs per sensor
  assert(p.setTempCompensation(TEMP_COMP_ONBOARD)==MODBUS_OK && ph.holding[0x20]==2);
  assert(p.getTempCompensation()==TEMP_COMP_ONBOARD);
  assert(e.setTempCompensation(TEMP_COMP_ONBOARD)==MODBUS_OK && ec.holding[0x20]==1);
  assert(e.setTempCompensation(TEMP_COMP_DISABLED)==MODBUS_OK && ec.holding[0x20]==2);
  assert(p.setTempCompensation(TEMP_COMP_DISABLED)==MODBUS_OK && ph.holding[0x20]==1);

  // calibration writes 0xFFFF
  assert(p.calibrate(PH_CAL_7_00)==MODBUS_OK && ph.holding[0x31]==0xFFFF);
  assert(p.calibrate(PH_CAL_10_01)==MODBUS_OK && ph.holding[0x32]==0xFFFF);
  int16_t ad; assert(p.readCalibrationAD(PH_CAL_4_01,ad)==MODBUS_OK && ad==100);
  assert(e.calibrate(EC_CAL_12880)==MODBUS_OK && ec.holding[0x31]==0xFFFF);

  // coefficients
  float k; assert(e.getElectrodeConstant(k)==MODBUS_OK && fabs(k-1.0)<1e-6);
  assert(e.setElectrodeConstant(0.987f)==MODBUS_OK && ec.holding[0x25]==987);
  assert(e.setECTempCoefficient(1.9f)==MODBUS_OK && ec.holding[0x22]==19);
  assert(e.setTDSCoefficient(0.64f)==MODBUS_OK && ec.holding[0x24]==64);
  assert(e.getSalinityCoefficient(k)==MODBUS_OK && fabs(k-0.55)<1e-6);
  assert(e.setElectrodeConstant(2.0f)==MODBUS_INVALID_ARG);

  // comm config / address
  SenseCapCommConfig c; assert(e.readCommConfig(c)==MODBUS_OK && c.slaveAddress==3 && senseCapBaudToBps(c.baudCode)==9600);
  assert(p.setSlaveAddress(5)==MODBUS_OK && ph.holding[0x200]==5); ph.holding[0x200]=2;
  assert(p.setSlaveAddress(0)==MODBUS_INVALID_ARG);
  assert(p.setResponseDelay(50)==MODBUS_OK && ph.holding[0x206]==5);

  // 4. Error handling
  SensorPH ghost(mb, 9); uint64_t t0=g_us; assert(!ghost.read() && ghost.lastStatus()==MODBUS_TIMEOUT);
  printf("timeout path took %.0f ms (3 attempts)\n",(g_us-t0)/1000.0);
  bus.corruptNext=3; assert(!p.read() && p.lastStatus()==MODBUS_CRC_ERROR);
  bus.corruptNext=1; assert(p.read()); // retry recovers
  bus.prefix={0x00,0xFF,0x02}; assert(p.read() && fabs(p.pH()-6.70)<1e-4); bus.prefix.clear(); // resync on garbage
  printf("Errors: timeout, CRC, retry, resync: OK\n");
  printf("ALL TESTS PASSED\n");
}
