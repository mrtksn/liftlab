/* Compile the production output adapter against recorded GPIO/LEDC operations, for each chip. */
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "../runner/fc/esp32/main/outputs.c"
#include "../runner/fc/esp32/main/config.c"
#include "../runner/fc/esp32/main/hw_migration.h"
enum { RLINK_ELRS = 0, RLINK_ESPNOW, RLINK_WIFI, RLINK_SERIAL, RLINK_NRF24 };   /* (the saved blobs' retired radio fields, as radio_link.h numbered them: the migration still carries them) */
static ledc_timer_config_t timer_cfg[2][4];
static ledc_channel_config_t channels[2][8];
static uint32_t duty[2][8];static int stopped[2][8],held[2][8],gpio_level[64],gpio_pulled[64],calls,fail_at;   /* (held: the level a stopped channel rests at) */
static int fail(void){return ++calls==fail_at;}
int gpio_set_level(int pin,int value){if(fail())return -1;gpio_level[pin]=value;return 0;}
int gpio_set_pull_mode(int pin,int pull){assert(pull==GPIO_PULLDOWN_ONLY);gpio_pulled[pin]=1;return fail()?-1:0;}
int gpio_set_direction(int pin,int mode){assert(mode==GPIO_MODE_OUTPUT && !gpio_level[pin] && gpio_pulled[pin]);return fail()?-1:0;}
int ledc_timer_config(const ledc_timer_config_t *c){if(fail())return -1;timer_cfg[c->speed_mode][c->timer_num]=*c;return 0;}
int ledc_channel_config(const ledc_channel_config_t *c){if(fail())return -1;channels[c->speed_mode][c->channel]=*c;duty[c->speed_mode][c->channel]=c->duty;stopped[c->speed_mode][c->channel]=0;return 0;}
int ledc_set_duty(int m,int ch,uint32_t d){if(fail())return -1;duty[m][ch]=d;return 0;}
int ledc_update_duty(int m,int ch){if(fail())return -1;stopped[m][ch]=0;return 0;}
int ledc_stop(int m,int ch,uint32_t idle){if(idle&&fail())return -1;stopped[m][ch]=1;held[m][ch]=(int)idle;duty[m][ch]=0;return 0;}   /* (a line pulled low: that always works) */
static uint32_t motor_actual(int i){return duty[motor_mode[i]][motor_ch[i]];}
static hw_config config(void){hw_config c={0};c.version=HW_VERSION;memset(c.motor_pin,-1,sizeof c.motor_pin);memset(c.servo_pin,-1,sizeof c.servo_pin);memset(c.motor_max_pct,100,sizeof c.motor_max_pct);no_drives(&c);no_encoders(&c);c.bus_tx=c.bus_rx=c.bus_dir=c.can_tx=c.can_rx=-1;c.can_kbps=1000;c.bus_baud=1000000;c.brushed_hz=20000;c.esc_hz=400;c.esc_min_us=1000;c.esc_max_us=2000;c.servo_center_us[0]=1500;c.servo_us_per_rad[0]=636;return c;}
/* ── H-bridges: what the motor gets, worked out from the pins as each chip does ── */
/* The share of the time a PWM input is high (its channel's duty, or the level it's held at). */
static float high(int i,int p){const int m=drive_mode[i][p],ch=drive_ch[i][p];return stopped[m][ch]?(float)held[m][ch]:duty[m][ch]/1023.0f;}
/* Bridge i: the average voltage its motor gets (a share of the supply, forward positive), and the share of the time its
 * two ends are joined (it brakes) and that they are open (it runs on). A chip's inputs rise together (one timer). */
static void motor_gets(const hw_config *c,int i,float *v,float *brakes,float *open){
  const int k=c->drive_kind[i];
  if(k==HW_DRIVE_IN_IN){const float a=high(i,0),b=high(i,1);*v=a-b;*brakes=a<b?a:b;*open=1-(a>b?a:b);}          /* DRV8833: 1 0 forward, 0 1 back, 1 1 brakes, 0 0 open */
  else if(k==HW_DRIVE_PWM_DIR){const float d=high(i,0);*v=gpio_level[c->drive_pin[1][i]]?-d:d;*brakes=1-d;*open=0;}   /* DRV8838: brakes while its PWM is low */
  else{const float d=high(i,0);const int a=gpio_level[c->drive_pin[1][i]],b=gpio_level[c->drive_pin[2][i]];   /* TB6612 */
    *v=d*(a-b);*brakes=a&&b?1:a||b?1-d:0;*open=1-*brakes-fabsf(*v);}
}
static void bridges(void){
  char log[200];hw_config c=config();float v,b,o;
  c.motor_pin[0]=1;c.servo_pin[0]=2;                                        /* (they come first: the drives' channels follow) */
  c.drive_kind[0]=HW_DRIVE_IN_IN;c.drive_pin[0][0]=4;c.drive_pin[1][0]=5;
  c.drive_kind[1]=HW_DRIVE_PWM_DIR;c.drive_pin[0][1]=6;c.drive_pin[1][1]=7;
  for(int brake=0;brake<4;brake++)for(int third=0;third<2;third++){   /* (brake: 1 between the pulses, 2 at zero, 3 both) */
    if(third){c.drive_kind[1]=HW_DRIVE_PWM_IN_IN;c.drive_pin[0][1]=6;c.drive_pin[1][1]=7;c.drive_pin[2][1]=8;}else c.drive_kind[1]=HW_DRIVE_PWM_DIR;
    c.drive_brake[0]=c.drive_brake[1]=(uint8_t)brake;memset(gpio_level,0,sizeof gpio_level);
    assert(!hw_outputs_init(&c,log,sizeof log)&&strstr(log,"2 H-bridges at 20000 Hz"));
    for(int i=0;i<2;i++){motor_gets(&c,i,&v,&b,&o);assert(v==0);for(int p=0;p<(i?1:2);p++){assert(high(i,p)==0);assert(timer_cfg[drive_mode[i][p]][3].freq_hz==20000u&&channels[drive_mode[i][p]][drive_ch[i][p]].timer_sel==3);}}
    for(int k=-20;k<=20;k++){const float x=k/20.0f;const float q[4]={1000,1500,x,-x};assert(!hw_outputs_raw(q,4));
      for(int i=0;i<2;i++){const float want=i?-x:x;motor_gets(&c,i,&v,&b,&o);assert(fabsf(v-want)<0.002f);
        const int stays=(k?brake&1:brake>>1)||(i&&!third);                                 /* (PWM and direction: that chip always brakes) */
        if(i&&third&&k)continue;                                            /* (a TB6612 brakes between the pulses by itself) */
        assert(fabsf((stays?b:o)-(1-fabsf(want)))<0.002f);}}
    {const float q[4]={1000,1500,NAN,NAN};assert(!hw_outputs_raw(q,4));for(int i=0;i<2;i++){motor_gets(&c,i,&v,&b,&o);assert(v==0&&high(i,0)==0&&(i?third?o==1:b==1:o==1));}assert(isnan(hw_outputs_drive(0)));}
    {const float q[4]={1000,1500,7,-INFINITY};assert(!hw_outputs_raw(q,4));motor_gets(&c,0,&v,&b,&o);assert(v>0.999f&&hw_outputs_drive(0)==1);motor_gets(&c,1,&v,&b,&o);assert(v==0&&isnan(hw_outputs_drive(1)));}
    hw_outputs_hush();for(int i=0;i<2;i++){assert(high(i,0)==0);if(!i)assert(high(i,1)==0);else for(int p=1;p<2+third;p++)assert(gpio_level[c.drive_pin[p][i]]==0);}
    {const float q[4]={1000,1500,-0.5f,0.25f};assert(!hw_outputs_raw(q,4));motor_gets(&c,0,&v,&b,&o);assert(fabsf(v+0.5f)<0.002f);motor_gets(&c,1,&v,&b,&o);assert(fabsf(v-0.25f)<0.002f);}
    hw_outputs_safe();for(int i=0;i<2;i++){motor_gets(&c,i,&v,&b,&o);assert(v==0&&hw_outputs_drive(i)==0&&(brake>>1||(i&&!third)?b:o)==1);}
  }
  /* a slower side: the wiring's own limits, forward and back */
  c.drive_lo[0]=-0.25f;c.drive_hi[0]=0.6f;assert(!hw_outputs_init(&c,log,sizeof log));
  {float sf[16],lo[16],hi[16];uint32_t off;assert(hw_outputs_raw_info(sf,lo,hi,&off,16)==4&&off==0xE&&lo[2]==-0.25f&&hi[2]==0.6f&&lo[3]==-1&&hi[3]==1&&sf[2]==0&&sf[3]==0);
   for(int k=0;k<2;k++){const float q[4]={1000,1500,k?1:-1,0};assert(!hw_outputs_raw(q,4));motor_gets(&c,0,&v,&b,&o);assert(fabsf(v-(k?0.6f:-0.25f))<0.002f&&hw_outputs_drive(0)==(k?0.6f:-0.25f));}}
  /* PWM without a direction (a MOSFET): one way only, and it runs on */
  {hw_config m=c;m.drive_kind[1]=HW_DRIVE_PWM_DIR;m.drive_pin[1][1]=m.drive_pin[2][1]=-1;m.drive_lo[1]=0;memset(gpio_level,0,sizeof gpio_level);memset(gpio_pulled,0,sizeof gpio_pulled);assert(!hw_outputs_init(&m,log,sizeof log)&&gpio_pulled[6]&&!gpio_pulled[7]);
   const float in[4]={0.5f,-0.5f,NAN,2},want[4]={0.5f,0,0,1};for(int k=0;k<4;k++){const float q[4]={1000,1500,0,in[k]};assert(!hw_outputs_raw(q,4)&&fabsf(high(1,0)-want[k])<0.002f);}hw_outputs_hush();assert(high(1,0)==0);hw_outputs_safe();assert(high(1,0)==0);}
  assert(!hw_outputs_init(&c,log,sizeof log));
  /* whatever fails, no motor keeps turning, and nothing goes out again */
  const float q[4]={1000,1500,0.5f,-0.5f};calls=0;assert(!hw_outputs_raw(q,4));const int writes=calls;
  for(int f=1;f<=writes;f++){fail_at=0;assert(!hw_outputs_init(&c,log,sizeof log));calls=0;fail_at=f;assert(hw_outputs_raw(q,4));fail_at=0;
    for(int i=0;i<2;i++){motor_gets(&c,i,&v,&b,&o);assert(v==0&&high(i,0)==0);}assert(hw_outputs_raw(q,4)==-1&&hw_outputs_drive(0)==0);}
  stop_outputs();calls=fail_at=0;assert(!hw_outputs_init(&c,log,sizeof log));const int setup=calls;stop_outputs();
  for(int f=1;f<=setup;f++){calls=0;fail_at=f;assert(hw_outputs_init(&c,log,sizeof log));fail_at=0;assert(hw_outputs_raw(q,4)==-1);}
}
/* ── what a stop does, and a bus motor's value for its driver ── */
static void stops(void){
  char log[200];hw_config c=config();c.motor_pin[0]=1;for(int j=0;j<3;j++){c.servo_pin[j]=(int8_t)(10+j);c.servo_center_us[j]=1500;c.servo_stop[j]=(uint8_t)j;}
  for(int i=0;i<4;i++){c.drive_kind[i]=i==3?HW_DRIVE_CAN:HW_DRIVE_SERIAL;c.drive_stop[i]=(uint8_t)(i%3);c.drive_lo[i]=-3.2f;c.drive_hi[i]=2.9f;}
  assert(!hw_outputs_init(&c,log,sizeof log)&&strstr(log,"3 servos, 4 motors on a bus"));
  const uint32_t mid=(uint32_t)(1500*50*16384.0f/1e6f);
  assert(duty[0][servo_ch[0]]==mid&&!duty[0][servo_ch[1]]&&!duty[0][servo_ch[2]]);   /* from the start: its middle; the ones that hold or let go: no pulses */
  float sf[16],lo[16],hi[16];uint32_t off;assert(hw_outputs_raw_info(sf,lo,hi,&off,16)==8&&off==0xFE);
  assert(sf[0]==1000&&sf[1]==1500&&isinf(sf[2])&&isnan(sf[3])&&sf[4]==0&&isinf(sf[5])&&isnan(sf[6])&&sf[7]==0&&lo[4]==-3.2f&&hi[7]==2.9f);
  for(int i=0;i<4;i++)assert(isnan(hw_outputs_drive(i)));                    /* nothing sent yet */
  const float q[8]={1200,1600,1700,NAN,1.5f,-9,0.5f,NAN};assert(!hw_outputs_raw(q,8));
  assert(duty[0][servo_ch[1]]==(uint32_t)(1700*50*16384.0f/1e6f)&&!duty[0][servo_ch[2]]);
  assert(hw_outputs_drive(0)==1.5f&&hw_outputs_drive(1)==-3.2f&&hw_outputs_drive(2)==0.5f&&isnan(hw_outputs_drive(3))&&isnan(hw_outputs_drive(12))&&isnan(hw_outputs_drive(-1)));
  hw_outputs_hush();assert(hw_outputs_drive(0)==1.5f);                       /* (asleep: a bus motor stays as it was told last) */
  hw_outputs_safe();assert(hw_outputs_drive(0)==0&&hw_outputs_drive(1)==-3.2f&&isnan(hw_outputs_drive(2))&&hw_outputs_drive(3)==0);
}
/* ── the joints' settings: a line each, as the page sends them ── */
static int in_pin[40],out_pin[40],n_in,n_out;
static void line(hw_config *c,const char *l,const char *bad){   /* bad: what its refusal says (it changes nothing then) */
  char e[96]="";const hw_config was=*c;const int r=hw_set(c,l,e,sizeof e);
  if(bad?!(r&&strstr(e,bad)&&!memcmp(&was,c,sizeof was)):r){printf("%s: %d %s\n",l,r,e);assert(0);}
}
static const char *fmt(const char *f,...){static char t[4][128];static int k;va_list a;va_start(a,f);char *o=t[k++&3];const int n=vsnprintf(o,128,f,a);va_end(a);assert(n<128);return o;}
static void settings_joints(void){
  hw_config d;hw_defaults(&d);for(int p=0;p<SOC_GPIO_PIN_COUNT;p++)if(p!=d.sda&&p!=d.scl){if(lb_output_pin(p))out_pin[n_out++]=p;else if(lb_input_pin(p))in_pin[n_in++]=p;}
  const int *o=out_pin;char t[800];assert(!hw_joints(&d));hw_describe_joints(&d,t,sizeof t);assert(!strcmp(t,"drives= enc_counts= servo_stop= servo_bus=-1 can=-1"));
  hw_config c=d;const int c3=n_out<10;assert(n_out>=5);
  line(&c,fmt("drive_a=%d",o[0]),0);line(&c,"drives=1","drive 1: drive_b= needs an output GPIO");line(&c,fmt("drive_b=%d",o[1]),0);line(&c,"drives=1",0);
  assert(hw_joints(&c)&&hw_outputs_wired(&c)==1&&c.drive_brake[0]==3&&c.drive_stop[0]==0&&c.drive_lo[0]==-1&&c.drive_hi[0]==1);
  line(&c,fmt("motors=%d",o[1]),"used twice (bridge)");line(&c,"drives=3","drive_c= needs");line(&c,"drives=6","whole numbers, 1 to 5");line(&c,"drives=0","1 to 5");line(&c,"drives=1.5","whole numbers");
  line(&c,"drive_lo=-0.5",0);line(&c,"drive_hi=0.75",0);line(&c,"drive_lo=-1.5","a bridge takes -1 to 1");line(&c,"drive_hi=2","a bridge takes");line(&c,"drive_lo=0.1","a range around 0");line(&c,"drive_hi=nan","not a list");
  line(&c,"drive_stop=1","2 lets go");line(&c,"drive_stop=2",0);line(&c,"drive_stop=3","0 to 2");line(&c,"drive_brake=0",0);line(&c,"drive_brake=4","0 to 3");
  line(&c,"drive_a=99","whole numbers");line(&c,"drive_a=1,1,1,1,1,1,1,1,1,1,1,1,1","not a list");
  hw_describe_joints(&c,t,sizeof t);assert(strstr(t,fmt("drives=1 drive_a=%d drive_b=%d drive_c=-1 drive_lo=-0.5 drive_hi=0.75 drive_stop=2 drive_brake=0 enc_counts=",o[0],o[1])));
  /* one way: PWM alone */
  {hw_config m=d;line(&m,fmt("drive_a=%d",o[0]),0);line(&m,"drives=2","drive_b= needs an output GPIO for it (or drive_lo=0: one way)");line(&m,"drive_lo=0",0);line(&m,"drives=2",0);line(&m,"drive_lo=-1","one way");
   line(&m,fmt("drive_b=%d",o[1]),0);line(&m,"drive_lo=-1",0);line(&m,fmt("motors=%d",o[1]),"used twice (bridge)");}
  /* on a bus: the bus first */
  line(&c,"drives=1,4","on the serial bus: set servo_bus= first");line(&c,"drives=1,5","on the CAN bus: set can= first");
  line(&c,fmt("servo_bus=%d,%d,-1,1000000",o[2],o[3]),0);line(&c,"drives=1,4",0);line(&c,"servo_bus=-1","on the serial bus");line(&c,"drive_lo=-0.5,-3.14159",0);line(&c,"drive_stop=2,1",0);
  assert(c.bus_baud==1000000&&hw_outputs_wired(&c)==2);
  line(&c,fmt("servo_bus=%d,%d,-1,9000",o[2],o[3]),"9600 to 4000000 baud");line(&c,fmt("servo_bus=%d,%d",o[2],o[3]),"servo_bus=TX,RX,DIR,BAUD");line(&c,fmt("servo_bus=%d,%d,%d,57600",o[2],o[2],-1),"used twice (servo bus)");
  line(&c,fmt("servo_bus=%d,%d,%d,57600",o[2],o[3],o[4]),0);
  hw_describe_joints(&c,t,sizeof t);assert(strstr(t,fmt(" servo_bus=%d,%d,%d,57600 can=-1",o[2],o[3],o[4]))&&strstr(t,"drives=1,4 ")&&strstr(t," drive_lo=-0.5,-3.1416 "));
  line(&c,"drives=",0);assert(!c.drive_kind[0]&&c.drive_pin[0][0]==-1&&c.drive_brake[0]==3&&c.drive_stop[0]==0&&c.drive_lo[1]==-1);line(&c,"servo_bus=-1",0);assert(!hw_joints(&c));
  line(&c,fmt("can=%d,%d,1000",o[2],o[3]),0);line(&c,"drives=5",0);line(&c,"can=-1","on the CAN bus");line(&c,fmt("can=%d,%d,800",o[2],o[3]),"125, 250, 500 or 1000 kbit/s");line(&c,fmt("can=%d,%d,500",o[2],o[3]),0);
  line(&c,"drive_stop=1",0);hw_describe_joints(&c,t,sizeof t);assert(strstr(t,fmt(" can=%d,%d,500",o[2],o[3])));
#if CONFIG_IDF_TARGET_ESP32
  line(&c,fmt("can=%d,%d,500",in_pin[0],o[3]),"a free output pin");line(&c,fmt("can=%d,%d,500",o[2],in_pin[0]),0);   /* (34…39 only listen: fine for RX) */
#endif
  /* encoders */
  c=d;line(&c,"enc_counts=1320",LB_ENCODERS?"encoder 1: enc_a= and enc_b= need an input GPIO":"need an input");
  line(&c,fmt("enc_a=%d,%d",o[0],o[2]),0);line(&c,fmt("enc_b=%d,%d",o[1],o[3]),0);
#if LB_ENCODERS
  line(&c,"enc_counts=1320,28.5",0);line(&c,"enc_counts=0,28","no gap");line(&c,"enc_counts=-4","counts a turn");line(&c,"enc_counts=2000000","up to 1000000");line(&c,fmt("servos=%d",o[3]),"used twice (encoder)");
  hw_describe_joints(&c,t,sizeof t);assert(strstr(t,fmt(" enc_a=%d,%d enc_b=%d,%d enc_counts=1320,28.5 ",o[0],o[2],o[1],o[3])));
  {hw_config many=d;int any[80],na=0;for(int i=0;i<n_out;i++)any[na++]=o[i];for(int i=0;i<n_in;i++)any[na++]=in_pin[i];   /* (every pin that hears: as many as the chip counts, and one more) */
    char a[128]="enc_a=",b[128]="enc_b=",n[128]="enc_counts=";const int want=LB_ENCODERS<HW_MAX_ENC?LB_ENCODERS+1:HW_MAX_ENC;assert(2*want<=na);
    for(int i=0;i<want;i++){const char *s=i?",":"";snprintf(a+strlen(a),9,"%s%d",s,any[2*i]);snprintf(b+strlen(b),9,"%s%d",s,any[2*i+1]);snprintf(n+strlen(n),9,"%s12",s);}
    line(&many,a,0);line(&many,b,0);line(&many,n,want>(int)LB_ENCODERS?"5 encoders: this chip can't count more than 4":0);}
#else
  line(&c,"enc_counts=1320","1 encoders: this chip can't count more than 0");
#endif
  line(&c,"enc_counts=",0);assert(c.enc_pin[0][0]==-1&&!hw_joints(&c));
  /* a servo's stop: its channel may let go */
  line(&c,fmt("servos=%d,%d",o[0],o[1]),0);line(&c,"servo_stop=0,2",0);assert(hw_joints(&c));line(&c,"servo_stop=3","0 to 2");hw_describe_joints(&c,t,sizeof t);assert(strstr(t," servo_stop=0,2 "));line(&c,"servo_stop=",0);assert(!hw_joints(&c));
  /* too many outputs */
  c=d;{char a[128]="drives=4";for(int i=1;i<12;i++)strcat(a,",4");line(&c,fmt("servo_bus=%d,%d,-1,1000000",o[0],o[1]),0);line(&c,a,0);assert(hw_outputs_wired(&c)==12);
    if(!c3){char m[128]="motors=";for(int i=0;i<5;i++)snprintf(m+strlen(m),9,"%s%d",i?",":"",o[2+i]);line(&c,m,"17 motors, servos and drives: at most 16");}}
  if(LB_PWM_OUTPUTS==8){c=d;char a[64]="drive_a=",b[64]="drive_b=";for(int i=0;i<4;i++){snprintf(a+strlen(a),9,"%s%d",i?",":"",o[2*i]);snprintf(b+strlen(b),9,"%s%d",i?",":"",o[2*i+1]);}
    line(&c,a,0);line(&c,b,0);line(&c,"drives=1,1,1,1",0);line(&c,fmt("motors=%d",o[8]),"1 motors, 0 servos and 8 bridge inputs: this chip has 8 PWM outputs");line(&c,"drives=1,1,1",0);line(&c,fmt("motors=%d",o[8]),0);}
  /* what "show" prints, sent back in the page's order, is the same wiring */
  c=d;line(&c,fmt("drive_a=%d,-1",o[0]),0);line(&c,fmt("drive_b=%d,-1",o[1]),0);line(&c,"drive_lo=-0.8,-2.0944",0);line(&c,"drive_hi=1,1.5708",0);line(&c,"drive_stop=0,1",0);line(&c,"drive_brake=2,1",0);
  line(&c,fmt("servo_bus=%d,%d,-1,115200",o[2],o[3]),0);line(&c,"drives=1,4",0);
  hw_describe_joints(&c,t,sizeof t);hw_config back=d;const char *order[]={"drive_a","drive_b","drive_c","drive_lo","drive_hi","drive_stop","drive_brake","enc_a","enc_b","servo_stop","servo_bus","can","drives","enc_counts"};
  for(unsigned k=0;k<sizeof order/sizeof *order;k++){char copy[800];strcpy(copy,t);for(char *w=strtok(copy," ");w;w=strtok(0," "))if(!strncmp(w,order[k],strlen(order[k]))&&w[strlen(order[k])]=='=')line(&back,w,0);}
  assert(!memcmp(&back,&c,sizeof c));
  /* saved before the joints' motors (v21): the same wiring, none of them */
  {hw_config old=config(),got;old.version=21;old.motor_pin[2]=33;old.rt_hb_ms=750;memset((char*)&old+offsetof(hw_config,drive_kind),0x5A,sizeof old-offsetof(hw_config,drive_kind));hw_defaults(&got);
   assert(lb_hw_restore(&got,&old,offsetof(hw_config,drive_kind))&&got.version==HW_VERSION&&got.motor_pin[2]==33&&got.rt_hb_ms==750&&!hw_joints(&got)&&got.drive_pin[2][11]==-1&&got.drive_lo[0]==-1&&got.can_kbps==1000&&got.bus_baud==1000000);
   assert(!lb_hw_restore(&got,&old,sizeof old));}
  {char small[24];memset(small,42,sizeof small);hw_describe_joints(&c,small,16);assert(small[15]==0&&small[16]==42);}
}
int main(void){
  bridges();stops();settings_joints();
  char log[160];hw_config c=config();c.motor_pin[0]=4;c.motor_pin[1]=5;c.motor_pin[2]=6;c.servo_pin[0]=10;c.motor_driver[0]=c.motor_driver[2]=1;c.motor_max_pct[0]=60;
  assert(!hw_outputs_init(&c,log,sizeof log));
  assert(motor_actual(0)==0 && motor_actual(2)==0 && motor_actual(1)==6553);   /* stopped: MOSFETs at zero, the ESC at its minimum */
  for(int i=0;i<3;i++){int m=motor_mode[i],ch=motor_ch[i];ledc_timer_config_t *tc=&timer_cfg[m][channels[m][ch].timer_sel];assert(tc->freq_hz==(c.motor_driver[i]?20000u:400u));assert(tc->duty_resolution==(c.motor_driver[i]?10:14));}
  assert(timer_cfg[0][1].freq_hz==50);
  { float v[4]={1,2000,0.5f,1500};assert(!hw_outputs_raw(v,4));   /* a MOSFET's duty is capped at motor_max (60%) */
    assert(motor_actual(0)==613 && motor_actual(1)==13107 && motor_actual(2)==511);
    float w[4]={NAN,NAN,-1,1500};assert(!hw_outputs_raw(w,4));assert(motor_actual(0)==0 && motor_actual(1)==(uint32_t)(500*400*16384.0f/1e6f) && motor_actual(2)==0);
    float x[4]={2,2000,2,1500};assert(!hw_outputs_raw(x,4));assert(motor_actual(0)==613 && motor_actual(2)==1023);
    hw_outputs_safe();assert(motor_actual(0)==0 && motor_actual(2)==0 && motor_actual(1)==6553);
    /* light sleep: every line low, then the same channels again */
    hw_outputs_hush();for(int i=0;i<3;i++)assert(stopped[motor_mode[i]][motor_ch[i]]&&motor_actual(i)==0);assert(stopped[0][servo_ch[0]]);
    {float sf[4],lo[4],hi[4];uint32_t off;assert(hw_outputs_raw_info(sf,lo,hi,&off,4)==4&&off==8&&!hw_outputs_raw(sf,4));}
    for(int i=0;i<3;i++)assert(!stopped[motor_mode[i]][motor_ch[i]]);
    assert(!stopped[0][servo_ch[0]]&&motor_actual(0)==0&&motor_actual(1)==6553&&duty[0][servo_ch[0]]==(uint32_t)(1500*50*16384.0f/1e6f));
    fail_at=calls+1;assert(hw_outputs_raw(x,4));for(int i=0;i<3;i++)assert(stopped[motor_mode[i]][motor_ch[i]]);
    assert(hw_outputs_raw(x,4)==-1); }   /* stopped after an error: nothing more goes out */
  fail_at=0;calls=0;assert(!hw_outputs_init(&c,log,sizeof log));int setup_calls=calls;
  for(int f=1;f<=setup_calls;f++){calls=0;fail_at=f;assert(hw_outputs_init(&c,log,sizeof log));{float sf[16],lo[16],hi[16];uint32_t off;assert(!hw_outputs_raw_info(sf,lo,hi,&off,16)&&!off);}}
  fail_at=0;calls=0;
  c=config();for(int i=0;i<HW_MAX_MOTORS && i<LB_PWM_OUTPUTS-1;i++){c.motor_pin[i]=i+1;c.motor_driver[i]=i%2;}c.servo_pin[0]=40;
  assert(!hw_outputs_init(&c,log,sizeof log));{float sf[16],lo[16],hi[16];uint32_t off;const int nm=LB_PWM_OUTPUTS-1<HW_MAX_MOTORS?LB_PWM_OUTPUTS-1:HW_MAX_MOTORS;assert(hw_outputs_raw_info(sf,lo,hi,&off,16)==nm+1);}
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
    /* any other chip: its driver is in code (1), at any address no sensor is looked for at; always three channels */
    assert(!hw_set(&c,"pmon=1,65,1,0.01,0,0.1,2,0.1",e,sizeof e) && c.pmon_chip==HW_PMON_CODE && c.pmon_addr==65 && c.pmon_use[0]==1 && c.pmon_use[1]==0 && c.pmon_use[2]==2);
    hw_describe(&c,d,sizeof d);assert(strstr(d," pmon=1,65,1,0.01,0,0.1,2,0.1"));assert(!hw_set(&c,"pmon=1,8,3,0.1",e,sizeof e) && !hw_set(&c,"pmon=1,117,1,0.1",e,sizeof e) && c.pmon_use[2]==0);
    hw_describe(&c,d,sizeof d);assert(strstr(d," pmon=1,117,1,0.1,0,0.1,0,0.1"));
    const char *badc[]={"pmon=1,5,1,0.1","pmon=1,120,1,0.1","pmon=1,104,1,0.1","pmon=1,118,1,0.1","pmon=1,119,1,0.1","pmon=1,65,4,0.1","pmon=1,65,0,0.1","pmon=1,65,1,0.1,1,0.1","pmon=1,65,1,0","pmon=2,65,1,0.1"};
    for(unsigned i=0;i<sizeof badc/sizeof *badc;i++){hw_config b=c;if(!hw_set(&c,badc[i],e,sizeof e)){printf("taken: %s\n",badc[i]);assert(0);}assert(!memcmp(&b,&c,sizeof c));}
    {hw_config b=c;assert(!hw_set(&b,"imu=1,104",e,sizeof e)&&!hw_set(&b,"pmon=1,105,1,0.1",e,sizeof e)&&hw_set(&b,"pmon=1,104,1,0.1",e,sizeof e)&&strstr(e,"twice"));}   /* (the IMU's address is set: the other one is free) */
    assert(strstr(hw_i2c_name(0x40),"INA3221")&&strstr(hw_i2c_name(0x41),"INA"));
  }
  /* A fresh board drives nothing: no motor or servo pin until the wiring is sent. */
  assert(!hw_outputs_wired(&settings));for(int i=0;i<HW_MAX_MOTORS;i++)assert(settings.motor_pin[i]==-1);for(int j=0;j<HW_MAX_SERVOS;j++)assert(settings.servo_pin[j]==-1);
  assert(!hw_outputs_init(&settings,log,sizeof log)&&strstr(log,"0 ESCs")&&strstr(log,"0 MOSFETs")&&strstr(log,"0 servos"));{float sf[4],lo[4],hi[4];uint32_t off;assert(!hw_outputs_raw_info(sf,lo,hi,&off,4));}
  {hw_config w=settings;assert(!hw_set(&w,"motors=4",log,sizeof log)&&hw_outputs_wired(&w)==1);}
  assert(strstr(hw_i2c_name(0x0D),"QMC5883L")&&strstr(hw_i2c_name(0x1E),"HMC5883L")&&strstr(hw_i2c_name(0x68),"MPU")&&strstr(hw_i2c_name(0x77),"BMP180")&&!strcmp(hw_i2c_name(0x50),"unknown"));
  assert(!hw_check(&settings,log,sizeof log));assert(!hw_set(&settings,"motor_driver=1,0,1,0",log,sizeof log));assert(!hw_set(&settings,"motor_max=60,100,70,100",log,sizeof log));assert(!hw_set(&settings,"brushed_hz=30000",log,sizeof log));
  /* The flight firmware's settings are retired: hw_set doesn't take them, hw_retired says they're among them (the board
   * answers them as done, so an older page's wiring still installs), and show leaves them out. */
  {const char *gone[]={"radio=elrs,250,4","radio2=none","bind=x","fleet=x","peers=off","wifi=a,b","link=uart","link_topic=x","level=boot","level_yaw=0","mode=runtime","vref=16","crsf=-1","nrf24=-1","telemetry=20","elrs=250,4"};
   for(unsigned i=0;i<sizeof gone/sizeof *gone;i++){hw_config b=settings;assert(hw_retired(gone[i]));assert(hw_set(&b,gone[i],log,sizeof log));assert(!memcmp(&b,&settings,sizeof b));}
   const char *kept[]={"motors=4","rate=500","rt_hb=0.3","tof=82","levels=1","radios=1","mode"};for(unsigned i=0;i<sizeof kept/sizeof *kept;i++)assert(!hw_retired(kept[i]));
   char d[1200];hw_describe(&settings,d,sizeof d);assert(!strstr(d,"radio")&&!strstr(d,"level")&&!strstr(d,"vref")&&!strstr(d,"mode=")&&!strstr(d,"bind")&&!strstr(d,"crsf")&&strstr(d,"rt_hb=0.50"));
   hw_config r=settings;r.radio_kind=99;r.crsf_rx=r.crsf_tx=r.sda;r.peer_channel=40;strcpy(r.bind,"");assert(!hw_check(&r,log,sizeof log));}   /* (old radio values in a saved blob don't matter) */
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
  char text[800];hw_describe(&settings,text,sizeof text);assert(strstr(text,"motor_driver=") && strstr(text,"motor_max=") && strstr(text,"brushed_hz=30000"));
  struct {char text[8];char canary[8];} small;memset(&small,42,sizeof small);hw_describe(&settings,small.text,sizeof small.text);assert(small.text[7]==0);for(int i=0;i<8;i++)assert(small.canary[i]==42);
  /* An ESC with a stop pulse under its running range: stopped gets the stop pulse, any throttle the range. */
  {hw_config e;hw_defaults(&e);{const int mp[]={LB_MOTOR_PINS};char m[32];snprintf(m,sizeof m,"motors=%d,%d",mp[0],mp[1]);assert(!hw_set(&e,m,log,sizeof log));}assert(!hw_set(&e,"esc_hz=50",log,sizeof log));
   assert(!hw_set(&e,"esc_us=1070,1940,550",log,sizeof log)&&e.esc_stop_us==550);assert(!hw_set(&e,"esc_hz=490",log,sizeof log));assert(!hw_check(&e,log,sizeof log));
   {char d[1000];hw_describe(&e,d,sizeof d);assert(strstr(d,"esc_us=1070,1940,550"));}
   assert(!hw_outputs_init(&e,log,sizeof log));
   uint32_t stop=(uint32_t)(550.0f*490*16384.0f/1e6f),full=(uint32_t)(1940.0f*490*16384.0f/1e6f);
   assert(motor_actual(0)==stop&&motor_actual(1)==stop);   /* the first pulse is the stop pulse */
   {float sf[4],lo[4],hi[4];uint32_t off;assert(hw_outputs_raw_info(sf,lo,hi,&off,4)==2&&!off&&sf[0]==550&&sf[1]==550);}   /* and the runtime's safe value */
   float q[2]={1122,1940};assert(!hw_outputs_raw(q,2));assert(motor_actual(0)==(uint32_t)(1122.0f*490*16384.0f/1e6f)&&motor_actual(1)==full);
   hw_outputs_safe();assert(motor_actual(0)==stop&&motor_actual(1)==stop);
   const char *nostop[]={"esc_us=1070,1940,1000","esc_us=1070,1940,200","esc_us=1070,1940,550.5","esc_us=1070,1940,550,1"};
   for(unsigned i=0;i<4;i++){hw_config before=e;assert(hw_set(&e,nostop[i],log,sizeof log));assert(!memcmp(&e,&before,sizeof e));}
   assert(!hw_set(&e,"esc_us=1070,1940",log,sizeof log)&&e.esc_stop_us==0);   /* two values clear it */
   assert(!hw_outputs_init(&e,log,sizeof log));assert(motor_actual(0)==(uint32_t)(1070.0f*490*16384.0f/1e6f));
   e.esc_stop_us=1000;assert(hw_check(&e,log,sizeof log));}
  {hw_config u;hw_defaults(&u);assert(u.link_tx==-1&&u.link_rx==-1);   /* the companion link on pins of its own */
#if CONFIG_IDF_TARGET_ESP32
   assert(!hw_set(&u,"link_uart=32,34",log,sizeof log)&&u.link_tx==32&&u.link_rx==34&&!hw_check(&u,log,sizeof log));   /* (34: input only, fine for RX) */
   assert(hw_set(&u,"link_uart=34,32",log,sizeof log));                        /* an input-only pin can't send */
   assert(hw_set(&u,"motors=32",log,sizeof log)&&strstr(log,"twice"));          /* a pin used twice */
   assert(hw_set(&u,"link_uart=32",log,sizeof log));
#elif CONFIG_IDF_TARGET_ESP32C3
   assert(hw_set(&u,"link_uart=4,5",log,sizeof log)&&strstr(log,"no spare UART"));
#endif
   assert(!hw_set(&u,"link_uart=-1",log,sizeof log)&&u.link_tx==-1&&!hw_check(&u,log,sizeof log));
   hw_config v12=u;v12.version=12;v12.link_mqtt=1;hw_config r;hw_defaults(&r);assert(lb_hw_restore(&r,&v12,offsetof(hw_config,link_tx))&&r.link_mqtt==1&&r.link_tx==-1&&r.version==HW_VERSION&&!hw_check(&r,log,sizeof log));}
  /* the runtime: its channels, raw pulses and duty, the settings and the v20 blobs */
  { hw_config r=config();r.motor_pin[0]=4;r.motor_pin[1]=5;r.servo_pin[0]=10;r.motor_driver[1]=1;r.motor_max_pct[1]=50;r.esc_stop_us=900;
    assert(!hw_outputs_init(&r,log,sizeof log));
    float sf[16],lo[16],hi[16];uint32_t off;assert(hw_outputs_raw_info(sf,lo,hi,&off,16)==3&&off==4);
    assert(sf[0]==900 && lo[0]==500 && hi[0]==2480 && sf[1]==0 && hi[1]==0.5f && sf[2]==1500 && hi[2]==2500);
    float v[3]={1500,0.4f,2000};assert(!hw_outputs_raw(v,3));
    assert(motor_actual(0)==(uint32_t)(1500*400*16384.0f/1e6f) && motor_actual(1)==(uint32_t)(0.4f*1023) && duty[0][servo_ch[0]]==(uint32_t)(2000*50*16384.0f/1e6f));
    float w[3]={NAN,0.9f,9000};assert(!hw_outputs_raw(w,3));
    assert(motor_actual(0)==(uint32_t)(500*400*16384.0f/1e6f) && motor_actual(1)==(uint32_t)(0.5f*1023) && duty[0][servo_ch[0]]==(uint32_t)(2500*50*16384.0f/1e6f));
    hw_defaults(&r);
    assert(!hw_set(&r,"rt_hb=0.3",log,sizeof log)&&r.rt_hb_ms==300&&!hw_set(&r,"rt_hb=0",log,sizeof log)&&r.rt_hb_ms==0&&hw_set(&r,"rt_hb=-1",log,sizeof log)&&hw_set(&r,"rt_hb=11",log,sizeof log));
    { char t[1400]; r.rt_hb_ms=500; hw_describe(&r,t,sizeof t); assert(strstr(t," rt_hb=0.50")); }
    hw_config old20=config();old20.version=20;old20.gyro_bias[1]=0.25f;hw_config got=config();got.rt_mode=0;got.rt_hb_ms=500;
    assert(lb_hw_restore(&got,&old20,offsetof(hw_config,rt_mode))&&got.gyro_bias[1]==0.25f&&got.rt_mode==0&&got.rt_hb_ms==500&&got.version==HW_VERSION);
    hw_config d;hw_defaults(&d);assert(d.rt_hb_ms==500);
  }
  puts("Motor output tests passed: the runtime's raw outputs, the retired settings, nothing driven by default, I2C address names, mixed timers, zero startup/stop, caps, invalid throttle, setup/write failures, channel limits, v2–v19 migration, the TOF250 address, the power monitor (pmon=), the level setting, the IMU's power switch (imu_power=), its calibration (acc_bias=, acc_scale=, gyro_bias=), a second pack's voltage (battery2=), ESC stop pulses, the link on pins of its own, the joints' bridges, buses, encoders and stops.");
}
