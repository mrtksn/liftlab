/* Compile the production output adapter against recorded GPIO/LEDC operations, for each chip. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../runner/fc/esp32/main/outputs.c"
#include "../runner/fc/esp32/main/config.c"
#include "../runner/fc/esp32/main/hw_migration.h"
static ledc_timer_config_t timer_cfg[2][4];
static ledc_channel_config_t channels[2][8];
static uint32_t duty[2][8];static int stopped[2][8],gpio_low[64],gpio_pulled[64],calls,fail_at;
static int fail(void){return ++calls==fail_at;}
int gpio_set_level(int pin,int value){assert(!value);gpio_low[pin]=1;return fail()?-1:0;}
int gpio_set_pull_mode(int pin,int pull){assert(pull==GPIO_PULLDOWN_ONLY);gpio_pulled[pin]=1;return fail()?-1:0;}
int gpio_set_direction(int pin,int mode){assert(mode==GPIO_MODE_OUTPUT && gpio_low[pin] && gpio_pulled[pin]);return fail()?-1:0;}
int ledc_timer_config(const ledc_timer_config_t *c){if(fail())return -1;timer_cfg[c->speed_mode][c->timer_num]=*c;return 0;}
int ledc_channel_config(const ledc_channel_config_t *c){if(fail())return -1;channels[c->speed_mode][c->channel]=*c;duty[c->speed_mode][c->channel]=c->duty;stopped[c->speed_mode][c->channel]=0;return 0;}
int ledc_set_duty(int m,int ch,uint32_t d){if(fail())return -1;duty[m][ch]=d;return 0;}
int ledc_update_duty(int m,int ch){(void)m;(void)ch;return fail()?-1:0;}
int ledc_stop(int m,int ch,uint32_t idle){assert(!idle);stopped[m][ch]=1;duty[m][ch]=0;return 0;}
static uint32_t motor_actual(int i){return duty[motor_mode[i]][motor_ch[i]];}
static hw_config config(void){hw_config c={0};c.version=HW_VERSION;memset(c.motor_pin,-1,sizeof c.motor_pin);memset(c.servo_pin,-1,sizeof c.servo_pin);memset(c.motor_max_pct,100,sizeof c.motor_max_pct);c.brushed_hz=20000;c.esc_hz=400;c.esc_min_us=1000;c.esc_max_us=2000;c.servo_center_us[0]=1500;c.servo_us_per_rad[0]=636;return c;}
int main(void){
  char log[160];hw_config c=config();c.motor_pin[0]=4;c.motor_pin[1]=5;c.motor_pin[2]=6;c.servo_pin[0]=10;c.motor_driver[0]=c.motor_driver[2]=1;c.motor_max_pct[0]=60;
  assert(!hw_outputs_init(&c,log,sizeof log));assert(hw_outputs_ok(3,1,log,sizeof log));
  assert(motor_actual(0)==0 && motor_actual(2)==0 && motor_actual(1)==6553);
  for(int i=0;i<3;i++){int m=motor_mode[i],ch=motor_ch[i];ledc_timer_config_t *tc=&timer_cfg[m][channels[m][ch].timer_sel];assert(tc->freq_hz==(c.motor_driver[i]?20000u:400u));assert(tc->duty_resolution==(c.motor_driver[i]?10:14));}
  assert(timer_cfg[0][1].freq_hz==50);
  fc_out o={0};o.motor[0]=1;o.motor[1]=1;o.motor[2]=0.5f;hw_outputs_set(&o,3,1);
  assert(motor_actual(0)==613 && motor_actual(1)==13107 && motor_actual(2)==511);
  o.motor[0]=NAN;o.motor[1]=NAN;o.motor[2]=-1;hw_outputs_set(&o,3,1);assert(motor_actual(0)==0 && motor_actual(1)==6553 && motor_actual(2)==0);
  o.motor[0]=2;o.motor[2]=2;hw_outputs_set(&o,3,1);assert(motor_actual(0)==613 && motor_actual(2)==1023);
  hw_outputs_safe();assert(motor_actual(0)==0 && motor_actual(2)==0 && motor_actual(1)==6553);
  hw_outputs_set(&o,1,0);assert(motor_actual(2)==0); /* no leftover duty on unused outputs */
  fail_at=calls+1;hw_outputs_set(&o,3,1);assert(!hw_outputs_ok(3,1,log,sizeof log));for(int i=0;i<3;i++)assert(stopped[motor_mode[i]][motor_ch[i]]);
  fail_at=0;calls=0;assert(!hw_outputs_init(&c,log,sizeof log));int setup_calls=calls;
  for(int f=1;f<=setup_calls;f++){calls=0;fail_at=f;assert(hw_outputs_init(&c,log,sizeof log));assert(!hw_outputs_ok(3,1,log,sizeof log));}
  fail_at=0;calls=0;
  c=config();for(int i=0;i<FC_MAX_MOTORS && i<LB_PWM_OUTPUTS-1;i++){c.motor_pin[i]=i+1;c.motor_driver[i]=i%2;}c.servo_pin[0]=40;
  assert(!hw_outputs_init(&c,log,sizeof log));assert(hw_outputs_ok(LB_PWM_OUTPUTS-1<FC_MAX_MOTORS?LB_PWM_OUTPUTS-1:FC_MAX_MOTORS,1,log,sizeof log));
  hw_config old=config(),restored=config();old.version=5;old.motor_pin[0]=27;old.imu_driver=3;old.mag_scale[0]=1.5f;
  assert(lb_hw_restore(&restored,&old,offsetof(hw_config,motor_driver)));assert(restored.motor_pin[0]==27 && restored.imu_driver==3 && restored.mag_scale[0]==1.5f);assert(restored.motor_driver[0]==0 && restored.motor_max_pct[0]==100 && restored.brushed_hz==20000);
  old.version=4;restored=config();restored.imu_driver=0;assert(lb_hw_restore(&restored,&old,(offsetof(hw_config,imu_driver)+3u)&~3u));assert(restored.motor_pin[0]==27 && restored.imu_driver==0);
  old.version=6;restored=config();assert(lb_hw_restore(&restored,&old,offsetof(hw_config,radio_kind)));
  old.version=7;old.radio_kind=RLINK_WIFI;restored=config();restored.radio_baud=115200;assert(lb_hw_restore(&restored,&old,offsetof(hw_config,radio_baud))&&restored.radio_kind==RLINK_WIFI&&restored.radio_baud==115200&&restored.version==HW_VERSION);old.radio_kind=0;
  old.version=8;old.radio_kind=RLINK_SERIAL;old.radio_baud=57600;restored=config();memset(restored.nrf_pin,-1,5);restored.radio_kbps=1000;assert(lb_hw_restore(&restored,&old,offsetof(hw_config,nrf_pin))&&restored.radio_baud==57600&&restored.nrf_pin[0]==-1&&restored.radio_kbps==1000&&restored.version==HW_VERSION);old.radio_kind=0;
  old.version=3;restored=config();assert(lb_hw_restore(&restored,&old,offsetof(hw_config,crsf_rx)));
  old.version=2;restored=config();assert(lb_hw_restore(&restored,&old,offsetof(hw_config,link_baud)));assert(restored.link_baud==115200);
  old.version=9;old.radio_kind=RLINK_NRF24;old.radio_kbps=250;restored=config();restored.radio2_kind=-1;assert(lb_hw_restore(&restored,&old,offsetof(hw_config,radio2_kind))&&restored.radio_kbps==250&&restored.radio2_kind==-1&&restored.version==HW_VERSION);old.radio_kind=0;
  old.version=10;old.radio2_kind=RLINK_NRF24;restored=config();restored.peer_channel=0;strcpy(restored.fleet,"liftlab");assert(lb_hw_restore(&restored,&old,offsetof(hw_config,peer_channel))&&restored.radio2_kind==RLINK_NRF24&&restored.peer_channel==0&&!strcmp(restored.fleet,"liftlab")&&restored.version==HW_VERSION);old.radio2_kind=0;
  old.version=11;old.peer_channel=6;restored=config();restored.esc_stop_us=0;assert(lb_hw_restore(&restored,&old,offsetof(hw_config,esc_stop_us))&&restored.peer_channel==6&&restored.esc_stop_us==0&&restored.version==HW_VERSION);old.peer_channel=0;
  old.version=13;old.link_tx=32;old.link_rx=35;restored=config();assert(lb_hw_restore(&restored,&old,offsetof(hw_config,level_mode))&&restored.link_tx==32&&restored.level_mode==0&&restored.version==HW_VERSION);old.link_tx=old.link_rx=-1;
  old.version=14;old.level_mode=1;restored=config();restored.batt2_pin=-1;restored.batt2_divider=11;assert(lb_hw_restore(&restored,&old,offsetof(hw_config,batt2_pin))&&restored.level_mode==1&&restored.batt2_pin==-1&&restored.batt2_divider==11&&restored.version==HW_VERSION);old.level_mode=0;
  old.version=15;old.batt2_pin=34;restored=config();restored.level_yaw=0;assert(lb_hw_restore(&restored,&old,offsetof(hw_config,level_yaw))&&restored.batt2_pin==34&&restored.level_yaw==0&&restored.version==HW_VERSION);old.batt2_pin=0;
  old.version=16;old.level_yaw=90;hw_defaults(&restored);
  assert(lb_hw_restore(&restored,&old,offsetof(hw_config,tof_addr)) && restored.level_yaw==90 && restored.tof_addr==0);
  old.version=17;old.tof_addr=0x52;old.pmon_addr=0x77;old.pmon_chip=3221;hw_defaults(&restored);   /* (v17: the pad after tof_addr isn't taken) */
  assert(lb_hw_restore(&restored,&old,(offsetof(hw_config,tof_addr)+1+3)&~3u) && restored.tof_addr==0x52 && restored.pmon_chip==0 && restored.pmon_addr==0x40 && restored.pmon_shunt[1]==0.1f);old.tof_addr=0;old.pmon_addr=0;old.pmon_chip=0;
  old.version=18;old.pmon_chip=3221;old.pmon_addr=0x40;hw_defaults(&restored);   /* v18: no IMU power switch */
  assert(lb_hw_restore(&restored,&old,offsetof(hw_config,imu_pwr_pin)) && restored.pmon_chip==3221 && restored.imu_pwr_pin==-1 && restored.imu_pwr_on==1);old.pmon_chip=0;old.pmon_addr=0;
  old.version=19;old.imu_pwr_pin=13;hw_defaults(&restored);   /* v19: no IMU calibration */
  assert(lb_hw_restore(&restored,&old,offsetof(hw_config,acc_bias)) && restored.imu_pwr_pin==13 && restored.acc_scale[2]==1 && restored.acc_bias[0]==0 && restored.gyro_bias[1]==0);old.imu_pwr_pin=0;
  old.version=HW_VERSION;old.motor_driver[0]=1;old.motor_max_pct[0]=70;assert(lb_hw_restore(&restored,&old,sizeof old));assert(restored.motor_driver[0]==1 && restored.motor_max_pct[0]==70);
  assert(!lb_hw_restore(&restored,&old,sizeof old-1));assert(!lb_hw_restore(&restored,&old,1));old.version=99;assert(!lb_hw_restore(&restored,&old,sizeof old));
  hw_config settings;hw_defaults(&settings);assert(settings.version==HW_VERSION && settings.brushed_hz==20000 && settings.motor_max_pct[0]==100 && settings.motor_driver[0]==0);
  { hw_config c = settings;
    assert(!hw_set(&c,"tof=82",log,sizeof log) && c.tof_addr==0x52);
    assert(hw_set(&c,"tof=104",log,sizeof log) && c.tof_addr==0x52);  /* automatic MPU address */
    assert(hw_set(&c,"tof=82.5",log,sizeof log) && c.tof_addr==0x52);
    assert(hw_set(&c,"imu=3,82",log,sizeof log) && c.imu_driver==0);
    assert(!hw_set(&c,"tof=-1",log,sizeof log) && c.tof_addr==0);
    /* imu_power=PIN[,LEVEL]: the IMU's supply on a GPIO */
    assert(!hw_set(&c,"imu_power=4",log,sizeof log) && c.imu_pwr_pin==4 && c.imu_pwr_on==1);
    assert(!hw_set(&c,"imu_power=4,0",log,sizeof log) && c.imu_pwr_pin==4 && c.imu_pwr_on==0);
    assert(hw_set(&c,"imu_power=4,2",log,sizeof log) && c.imu_pwr_on==0);
    assert(hw_set(&c,"imu_power=-2",log,sizeof log) && hw_set(&c,"imu_power=4.5",log,sizeof log) && c.imu_pwr_pin==4);
    { hw_config d=c; d.imu_pwr_pin=d.sda; assert(hw_check(&d,log,sizeof log) && strstr(log,"twice")); }
    { char t[1200]; hw_describe(&c,t,sizeof t); assert(strstr(t,"imu_power=")); }
    assert(!hw_set(&c,"imu_power=-1",log,sizeof log) && c.imu_pwr_pin==-1);
    /* the IMU's calibration: acc_bias=, acc_scale=, gyro_bias= in its axes */
    assert(!hw_set(&c,"acc_bias=0.05,-0.1,1.08",log,sizeof log) && c.acc_bias[2]==1.08f);
    assert(!hw_set(&c,"acc_scale=1.01,0.99,0.885",log,sizeof log) && c.acc_scale[2]==0.885f);
    assert(!hw_set(&c,"gyro_bias=-0.0576,-0.0101,0.0173",log,sizeof log) && c.gyro_bias[0]==-0.0576f);
    assert(hw_set(&c,"acc_scale=1,1,2",log,sizeof log) && strstr(log,"0.7 to 1.4") && c.acc_scale[2]==0.885f);
    assert(hw_set(&c,"acc_bias=0,0,5",log,sizeof log) && hw_set(&c,"gyro_bias=1,0,0",log,sizeof log) && hw_set(&c,"acc_bias=1,2",log,sizeof log));
    { char t[1200]; hw_describe(&c,t,sizeof t); assert(strstr(t,"acc_bias=0.05,-0.1,1.08") && strstr(t,"acc_scale=1.01,0.99,0.885") && strstr(t,"gyro_bias=-0.0576,-0.0101,0.0173")); }
    { hw_config d=c; d.acc_scale[0]=0; assert(hw_check(&d,log,sizeof log) && strstr(log,"IMU calibration")); }
  }
  { hw_config c = settings; char e[300], d[1200];   /* a power monitor: pmon=CHIP,ADDRESS,USE,SHUNT... */
    assert(c.pmon_chip==0);hw_describe(&c,d,sizeof d);assert(strstr(d," pmon=-1"));
    assert(!hw_set(&c,"pmon=3221,64,2,0.01,1,0.005,0,0.1",e,sizeof e) && c.pmon_chip==3221 && c.pmon_addr==0x40 && c.pmon_use[0]==2 && c.pmon_use[1]==1 && c.pmon_use[2]==0 && c.pmon_shunt[1]==0.005f);
    hw_describe(&c,d,sizeof d);assert(strstr(d," pmon=3221,64,2,0.01,1,0.005,0,0.1"));
    assert(!hw_set(&c,"pmon=219,69,1,0.1",e,sizeof e) && c.pmon_chip==219 && c.pmon_addr==69 && c.pmon_use[0]==1 && c.pmon_use[1]==0);
    const char *badp[]={"pmon=3221,68,1,0.01","pmon=3221,64,1,0.01,1,0.01","pmon=219,64,1,0.1,2,0.1","pmon=3221,64,0,0.1","pmon=3221,64,1,0","pmon=3221,64,4,0.1","pmon=228,64,1,0.1","pmon=3221,64,1","pmon=3221,64,1.5,0.1","pmon=3221,30,1,0.1","pmon=226,82,1,0.1"};
    {hw_config b=c;assert(!hw_set(&b,"tof=82",e,sizeof e));for(unsigned i=0;i<sizeof badp/sizeof *badp;i++){hw_config b2=b;assert(hw_set(&b,badp[i],e,sizeof e));assert(!memcmp(&b,&b2,sizeof b));}}
    assert(hw_set(&c,"imu=1,69",e,sizeof e)&&strstr(e,"twice"));   /* the INA219 at 0x45 and an IMU there */
    assert(!hw_set(&c,"pmon=-1",e,sizeof e) && c.pmon_chip==0 && c.pmon_use[0]==0);
    assert(strstr(hw_i2c_name(0x40),"INA3221")&&strstr(hw_i2c_name(0x41),"INA"));
  }
  /* A fresh board drives nothing: no motor or servo pin until the wiring is sent. */
  assert(!hw_outputs_wired(&settings));for(int i=0;i<FC_MAX_MOTORS;i++)assert(settings.motor_pin[i]==-1);for(int j=0;j<FC_MAX_JOINTS;j++)assert(settings.servo_pin[j]==-1);
  assert(!hw_outputs_init(&settings,log,sizeof log)&&strstr(log,"0 ESCs")&&strstr(log,"0 MOSFETs")&&strstr(log,"0 servos"));assert(!hw_outputs_ok(1,0,log,sizeof log));
  {hw_config w=settings;assert(!hw_set(&w,"motors=4",log,sizeof log)&&hw_outputs_wired(&w)==1);}
  assert(strstr(hw_i2c_name(0x0D),"QMC5883L")&&strstr(hw_i2c_name(0x1E),"HMC5883L")&&strstr(hw_i2c_name(0x68),"MPU")&&strstr(hw_i2c_name(0x77),"BMP180")&&!strcmp(hw_i2c_name(0x50),"unknown"));
  assert(!hw_check(&settings,log,sizeof log));assert(!hw_set(&settings,"motor_driver=1,0,1,0",log,sizeof log));assert(!hw_set(&settings,"motor_max=60,100,70,100",log,sizeof log));assert(!hw_set(&settings,"brushed_hz=30000",log,sizeof log));
  {hw_config c=settings;char e[200];assert(!hw_set(&c,"level=off",e,sizeof e)&&c.level_mode==1);assert(!hw_set(&c,"level=2.5,-4",e,sizeof e)&&c.level_mode==2&&c.level_deg[0]==2.5f&&c.level_deg[1]==-4.0f);
    char d[1200];hw_describe(&c,d,sizeof d);assert(strstr(d," level=2.5,-4.0"));
    assert(!hw_set(&c,"level=-81,39",e,sizeof e)&&c.level_deg[0]==-81.0f);   /* (a board on its edge) */
    assert(!hw_set(&c,"level_yaw=90",e,sizeof e)&&c.level_yaw==90.0f);hw_describe(&c,d,sizeof d);assert(strstr(d," level_yaw=90"));
    const char *badl[]={"level=175,0","level=0,95","level=1","level=up","level=1,2,3","level_yaw=200","level_yaw=x","level_yaw="};for(unsigned i=0;i<8;i++){hw_config b=c;assert(hw_set(&c,badl[i],e,sizeof e));assert(!memcmp(&b,&c,sizeof c));}
    assert(!hw_set(&c,"level=boot",e,sizeof e)&&c.level_mode==0);hw_describe(&c,d,sizeof d);assert(strstr(d," level=boot"));}
  {hw_config c=settings;char e[200],d[1200];assert(c.batt2_pin==-1);hw_describe(&c,d,sizeof d);assert(strstr(d," battery2=-1"));   /* a second pack's voltage */
    int a1=-1,a2=-1;for(int p=0;p<SOC_GPIO_PIN_COUNT&&a2<0;p++)if(lb_adc_pin(p)&&p!=c.sda&&p!=c.scl){if(a1<0)a1=p;else a2=p;}
    char l[40];snprintf(l,sizeof l,"battery2=%d,2",a2);assert(!hw_set(&c,l,e,sizeof e)&&c.batt2_pin==a2&&c.batt2_divider==2.0f);hw_describe(&c,d,sizeof d);snprintf(l,sizeof l," battery2=%d,2.0",a2);assert(strstr(d,l));
    snprintf(l,sizeof l,"battery=%d,11",a2);{hw_config b=c;assert(hw_set(&c,l,e,sizeof e)&&strstr(e,"twice"));assert(!memcmp(&b,&c,sizeof c));}   /* one pin for both packs */
    snprintf(l,sizeof l,"battery=%d,11",a1);assert(!hw_set(&c,l,e,sizeof e)&&c.batt_pin==a1);
    {hw_config b=c;assert(hw_set(&c,"battery2=4,40",e,sizeof e));assert(!memcmp(&b,&c,sizeof c));}
    assert(!hw_set(&c,"battery2=-1",e,sizeof e)&&c.batt2_pin==-1);}
  const char *bad[]={"motor_driver=2","motor_driver=0.5","motor_driver=NaN","motor_max=0","motor_max=101","motor_max=10.5","brushed_hz=999","brushed_hz=30001","brushed_hz=20000.5","motor_driver=1,0,1,0,1,0,1,0,1,0,1,0,1","brushed_hz=20000junk"};
  for(unsigned i=0;i<sizeof bad/sizeof *bad;i++){hw_config before=settings;assert(hw_set(&settings,bad[i],log,sizeof log));assert(!memcmp(&settings,&before,sizeof settings));}
  assert(!hw_set(&settings,"motor_driver=",log,sizeof log));assert(settings.motor_driver[0]==0 && settings.motor_driver[11]==0);assert(!hw_set(&settings,"motor_max=",log,sizeof log));assert(settings.motor_max_pct[0]==100);
  assert(!hw_set(&settings,"radio2=espnow,6",log,sizeof log));{rlink_cfg L2;assert(!hw_radio2(&settings,&L2)&&L2.kind==RLINK_ESPNOW&&L2.channel==6);}
  {const char *no2[]={"radio2=elrs,250,4","radio2=serial,115200,up","radio2=bogus"};for(unsigned i=0;i<3;i++){hw_config before=settings;assert(hw_set(&settings,no2[i],log,sizeof log));assert(!memcmp(&settings,&before,sizeof settings));}}
  {hw_config before=settings;assert(hw_set(&settings,"radio=wifi,ap,6",log,sizeof log)&&strstr(log,"ESP-NOW and Wi-Fi"));assert(!memcmp(&settings,&before,sizeof settings));}
  {char d[900];hw_describe(&settings,d,sizeof d);assert(strstr(d,"radio2=espnow,6"));}
  assert(!hw_set(&settings,"radio2=none",log,sizeof log)&&settings.radio2_kind==-1);
  assert(settings.peer_channel==0&&!hw_peers(&settings)&&!strcmp(settings.fleet,"liftlab"));
  assert(!hw_set(&settings,"peers=6",log,sizeof log)&&hw_peers(&settings)==6&&!hw_set(&settings,"fleet=our fleet",log,sizeof log)&&!strcmp(settings.fleet,"our fleet"));
  assert(!hw_set(&settings,"radio2=espnow,6",log,sizeof log));
  {const char *nop[]={"radio2=espnow,7","peers=14","peers=x","fleet=","fleet=12345678901234567890123456789012","radio2=ble"};for(unsigned i=0;i<6;i++){hw_config before=settings;assert(hw_set(&settings,nop[i],log,sizeof log));assert(!memcmp(&settings,&before,sizeof settings));}}
  {hw_config before=settings;assert(hw_set(&settings,"radio2=none",log,sizeof log)==0);assert(hw_set(&settings,"radio=wifi,ap,6",log,sizeof log)&&strstr(log,"Wi-Fi"));settings=before;}
  {char d[1000];hw_describe(&settings,d,sizeof d);assert(strstr(d,"peers=6")&&strstr(d,"fleet=(set, 9 characters)")&&!strstr(d,"our fleet"));}
  assert(!hw_set(&settings,"peers=off",log,sizeof log)&&!hw_peers(&settings)&&!hw_set(&settings,"radio2=none",log,sizeof log));
  char text[800];hw_describe(&settings,text,sizeof text);assert(strstr(text,"motor_driver=") && strstr(text,"motor_max=") && strstr(text,"brushed_hz=30000"));
  struct {char text[8];char canary[8];} small;memset(&small,42,sizeof small);hw_describe(&settings,small.text,sizeof small.text);assert(small.text[7]==0);for(int i=0;i<8;i++)assert(small.canary[i]==42);
  /* An ESC with a stop pulse under its running range: stopped gets the stop pulse, any throttle the range. */
  {hw_config e;hw_defaults(&e);{const int mp[]={LB_MOTOR_PINS};char m[32];snprintf(m,sizeof m,"motors=%d,%d",mp[0],mp[1]);assert(!hw_set(&e,m,log,sizeof log));}assert(!hw_set(&e,"esc_hz=50",log,sizeof log));
   assert(!hw_set(&e,"esc_us=1070,1940,550",log,sizeof log)&&e.esc_stop_us==550);assert(!hw_set(&e,"esc_hz=490",log,sizeof log));assert(!hw_check(&e,log,sizeof log));
   {char d[1000];hw_describe(&e,d,sizeof d);assert(strstr(d,"esc_us=1070,1940,550"));}
   assert(!hw_outputs_init(&e,log,sizeof log));
   uint32_t stop=(uint32_t)(550.0f*490*16384.0f/1e6f),idle=(uint32_t)((1070+0.06f*870)*490*16384.0f/1e6f),full=(uint32_t)(1940.0f*490*16384.0f/1e6f);
   assert(motor_actual(0)==stop&&motor_actual(1)==stop);   /* the first pulse is the stop pulse */
   fc_out q={0};q.motor[0]=0.06f;q.motor[1]=1;hw_outputs_set(&q,2,0);assert(motor_actual(0)==idle&&motor_actual(1)==full);
   q.motor[0]=NAN;q.motor[1]=-1;hw_outputs_set(&q,2,0);assert(motor_actual(0)==stop&&motor_actual(1)==stop);
   q.motor[0]=1;q.motor[1]=1;hw_outputs_set(&q,2,0);hw_outputs_safe();assert(motor_actual(0)==stop&&motor_actual(1)==stop);
   const char *nostop[]={"esc_us=1070,1940,1000","esc_us=1070,1940,200","esc_us=1070,1940,550.5","esc_us=1070,1940,550,1"};
   for(unsigned i=0;i<4;i++){hw_config before=e;assert(hw_set(&e,nostop[i],log,sizeof log));assert(!memcmp(&e,&before,sizeof e));}
   assert(!hw_set(&e,"esc_us=1070,1940",log,sizeof log)&&e.esc_stop_us==0);   /* two values clear it */
   assert(!hw_outputs_init(&e,log,sizeof log));assert(motor_actual(0)==(uint32_t)(1070.0f*490*16384.0f/1e6f));
   e.esc_stop_us=1000;assert(hw_check(&e,log,sizeof log));}
  /* The companion link over MQTT: link=mqtt,HOST[,PORT], link_topic=PREFIX; it needs a network and the Wi-Fi to itself. */
  {hw_config m;hw_defaults(&m);assert(!m.link_mqtt&&m.link_port==1883&&!strcmp(m.link_prefix,"liftlab"));
   {hw_config before=m;assert(hw_set(&m,"link=mqtt,192.168.1.100",log,sizeof log)&&strstr(log,"wifi=SSID")&&!memcmp(&m,&before,sizeof m));}   /* no network yet: refused, said why */
   assert(!hw_set(&m,"wifi=KL-CAM",log,sizeof log));                              /* (an open network: no password) */
   assert(!hw_set(&m,"link=mqtt,192.168.1.100",log,sizeof log)&&m.link_mqtt&&m.link_port==1883&&!strcmp(m.link_host,"192.168.1.100")&&!hw_check(&m,log,sizeof log));
   assert(!hw_set(&m,"link=mqtt,broker.local,1884",log,sizeof log)&&m.link_port==1884&&!strcmp(m.link_host,"broker.local"));
   assert(!hw_set(&m,"link_topic=liftlab/a13",log,sizeof log)&&!strcmp(m.link_prefix,"liftlab/a13"));
   {char d[1200];hw_describe(&m,d,sizeof d);assert(strstr(d,"link=mqtt,broker.local,1884 link_topic=liftlab/a13"));}
   const char *nolink[]={"link=mqtt,","link=mqtt,bad host","link=mqtt,h,0","link=mqtt,h,70000","link=mqtt,h,12x","link=tcp,h","link_topic=","link_topic=/a","link_topic=a/","link_topic=a/#","link_topic=a b"};
   for(unsigned i=0;i<sizeof nolink/sizeof *nolink;i++){hw_config before=m;assert(hw_set(&m,nolink[i],log,sizeof log));assert(!memcmp(&m,&before,sizeof m));}
   {hw_config w=m;assert(hw_set(&w,"radio=wifi,ap,6",log,sizeof log)&&strstr(log,"link=mqtt"));w.radio_kind=RLINK_WIFI;assert(hw_check(&w,log,sizeof log)&&strstr(log,"link=mqtt"));}
   {hw_config w=m;w.peer_channel=6;assert(hw_check(&w,log,sizeof log));}
   assert(!hw_set(&m,"link=uart",log,sizeof log)&&!m.link_mqtt&&!hw_check(&m,log,sizeof log));}
  {hw_config u;hw_defaults(&u);assert(u.link_tx==-1&&u.link_rx==-1);   /* the companion link on pins of its own */
#if CONFIG_IDF_TARGET_ESP32
   assert(!hw_set(&u,"link_uart=32,34",log,sizeof log)&&u.link_tx==32&&u.link_rx==34&&!hw_check(&u,log,sizeof log));   /* (34: input only, fine for RX) */
   assert(hw_set(&u,"link_uart=34,32",log,sizeof log));                        /* an input-only pin can't send */
   assert(hw_set(&u,"motors=32",log,sizeof log)&&strstr(log,"twice"));          /* a pin used twice */
   assert(hw_set(&u,"link_uart=32",log,sizeof log));
   assert(hw_set(&u,"radio=wifi,ap,6",log,sizeof log)&&strstr(log,"no memory for both"));   /* Wi-Fi and the link's UART: not both here */
   assert(hw_set(&u,"peers=6",log,sizeof log)&&strstr(log,"no memory for both"));
   {hw_config w=u;w.link_tx=w.link_rx=-1;assert(!hw_set(&w,"radio=wifi,ap,6",log,sizeof log)&&hw_set(&w,"link_uart=32,34",log,sizeof log));}
#elif CONFIG_IDF_TARGET_ESP32C3
   assert(hw_set(&u,"link_uart=4,5",log,sizeof log)&&strstr(log,"no spare UART"));
#endif
   assert(!hw_set(&u,"link_uart=-1",log,sizeof log)&&u.link_tx==-1&&!hw_check(&u,log,sizeof log));
   hw_config v12=u;v12.version=12;v12.link_mqtt=1;hw_config r;hw_defaults(&r);assert(lb_hw_restore(&r,&v12,offsetof(hw_config,link_tx))&&r.link_mqtt==1&&r.link_tx==-1&&r.version==HW_VERSION);}
  /* the runtime (mode=runtime): its channels, raw pulses and duty, the settings and the v20 blobs */
  { hw_config r=config();r.motor_pin[0]=4;r.motor_pin[1]=5;r.servo_pin[0]=10;r.motor_driver[1]=1;r.motor_max_pct[1]=50;r.esc_stop_us=900;
    assert(!hw_outputs_init(&r,log,sizeof log));
    float sf[16],lo[16],hi[16];assert(hw_outputs_raw_info(sf,lo,hi,16)==3);
    assert(sf[0]==900 && lo[0]==500 && hi[0]==2480 && sf[1]==0 && hi[1]==0.5f && sf[2]==1500 && hi[2]==2500);
    float v[3]={1500,0.4f,2000};assert(!hw_outputs_raw(v,3));
    assert(motor_actual(0)==(uint32_t)(1500*400*16384.0f/1e6f) && motor_actual(1)==(uint32_t)(0.4f*1023) && duty[0][servo_ch[0]]==(uint32_t)(2000*50*16384.0f/1e6f));
    float w[3]={NAN,0.9f,9000};assert(!hw_outputs_raw(w,3));
    assert(motor_actual(0)==(uint32_t)(500*400*16384.0f/1e6f) && motor_actual(1)==(uint32_t)(0.5f*1023) && duty[0][servo_ch[0]]==(uint32_t)(2500*50*16384.0f/1e6f));
    hw_defaults(&r);
    assert(!hw_set(&r,"mode=runtime",log,sizeof log)&&r.rt_mode==1&&!hw_set(&r,"mode=flight",log,sizeof log)&&r.rt_mode==0&&hw_set(&r,"mode=fly",log,sizeof log));
    assert(!hw_set(&r,"rt_hb=0.3",log,sizeof log)&&r.rt_hb_ms==300&&!hw_set(&r,"rt_hb=0",log,sizeof log)&&r.rt_hb_ms==0&&hw_set(&r,"rt_hb=-1",log,sizeof log)&&hw_set(&r,"rt_hb=11",log,sizeof log));
    { char t[1400]; r.rt_mode=1;r.rt_hb_ms=500; hw_describe(&r,t,sizeof t); assert(strstr(t,"mode=runtime rt_hb=0.50")); }
    hw_config old20=config();old20.version=20;old20.gyro_bias[1]=0.25f;hw_config got=config();got.rt_mode=0;got.rt_hb_ms=500;
    assert(lb_hw_restore(&got,&old20,offsetof(hw_config,rt_mode))&&got.gyro_bias[1]==0.25f&&got.rt_mode==0&&got.rt_hb_ms==500&&got.version==HW_VERSION);
    hw_config d;hw_defaults(&d);assert(d.rt_mode==0&&d.rt_hb_ms==500);
  }
  puts("Motor output tests passed: the runtime's raw outputs and mode=, nothing driven by default, I2C address names, mixed timers, zero startup/stop, caps, invalid throttle, setup/write failures, channel limits, v2–v19 migration, the TOF250 address, the power monitor (pmon=), the level setting, the IMU's power switch (imu_power=), its calibration (acc_bias=, acc_scale=, gyro_bias=), a second pack's voltage (battery2=), ESC stop pulses, the MQTT link settings, the link on pins of its own, a second radio link, the other drones' settings.");
}
