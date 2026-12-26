/* The motors' outputs: ESC pulse PWM, active-high brushed MOSFET duty PWM, servo PWM, and H-bridges by duty and sign. A
 * bus motor's (HW_DRIVE_SERIAL, HW_DRIVE_CAN) is only kept here for its driver (hw_outputs_drive; mot_core.h).
 * Each mode has dedicated timers; the channels keep the wiring's order (motors=, servos=, drives=), mixed drivers too.
 * The runtime's program sets them as raw values (hw_outputs_raw): pulses [µs], duties, a bus motor's own unit; NaN: let go. */
#include "hw.h"
#include "esp_board.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int8_t motor_ch[HW_MAX_MOTORS], motor_mode[HW_MAX_MOTORS], servo_ch[HW_MAX_SERVOS];
static int8_t drive_ch[HW_MAX_DRIVES][2], drive_mode[HW_MAX_DRIVES][2];   /* a bridge's PWM inputs: IN1 and IN2, or its PWM */
static volatile float drive_v[HW_MAX_DRIVES];                             /* what each drive was sent last */
static hw_config oc;
static int outputs_up;
/* A bridge's lines: how many (none: not a bridge). PWM and direction: without a direction pin it turns one way. */
static int drive_lines(int i){const int k=oc.drive_kind[i];return k==HW_DRIVE_IN_IN?2:k==HW_DRIVE_PWM_DIR?1+(oc.drive_pin[1][i]>=0):k==HW_DRIVE_PWM_IN_IN?3:0;}
static int bridge(int i){return drive_lines(i)>0;}
/* A motor's duty at 0 (stopped) or 1 (full): what it starts with, and its stop. */
static uint32_t motor_duty(int i,float t) {
  t=t>0?(t<1?t:1):0; /* NaN/negative -> off. */
  if(oc.motor_driver[i]) {
    float max=oc.motor_max_pct[i]*0.01f;if(t>max)t=max;
    return (uint32_t)(t*1023.0f); /* 10 bits; never use the overflowing 2^resolution endpoint. */
  }
  float us=t<=0 && oc.esc_stop_us>0?(float)oc.esc_stop_us:oc.esc_min_us+t*(oc.esc_max_us-oc.esc_min_us); /* stopped: the stop pulse, if the ESC has one */
  return (uint32_t)(us*oc.esc_hz*16384.0f/1e6f);
}
static uint32_t servo_duty(float us) {return (uint32_t)(us*50*16384.0f/1e6f);}
/* What a servo starts with, and gets when its program stops: its middle; or, if it is to let go or to hold (it was sent
 * nothing yet), no pulses. */
static uint32_t servo_start(int j) {return oc.servo_stop[j]==HW_STOP_ZERO?servo_duty(oc.servo_center_us[j]):0;}
/* Every line low, its channel kept: an ESC hears no pulses, a MOSFET is off, a servo goes limp, a bridge lets go. (A bus
 * motor has no line: it stays as its driver told it last.) */
static void lines_low(void) {
  for(int i=0;i<HW_MAX_MOTORS;i++)if(motor_ch[i]>=0)ledc_stop((ledc_mode_t)motor_mode[i],(ledc_channel_t)motor_ch[i],0);
  for(int j=0;j<HW_MAX_SERVOS;j++)if(servo_ch[j]>=0)ledc_stop(LEDC_LOW_SPEED_MODE,(ledc_channel_t)servo_ch[j],0);
  for(int i=0;i<HW_MAX_DRIVES;i++) {
    for(int p=0;p<2;p++)if(drive_ch[i][p]>=0)ledc_stop((ledc_mode_t)drive_mode[i][p],(ledc_channel_t)drive_ch[i][p],0);
    for(int p=1;p<drive_lines(i);p++)if(oc.drive_kind[i]!=HW_DRIVE_IN_IN)gpio_set_level(oc.drive_pin[p][i],0);
  }
}
static void drive_stops(int i) {if(oc.drive_stop[i]!=HW_STOP_HOLD)drive_v[i]=oc.drive_stop[i]==HW_STOP_OFF?NAN:0;}
static void stop_outputs(void) {outputs_up=0;lines_low();for(int i=0;i<HW_MAX_DRIVES;i++)if(oc.drive_kind[i])drive_stops(i);}
/* Light sleep (flight.c nap): PWM stands still while the chip sleeps, so every line is held low first. The next
 * hw_outputs_raw starts them again. */
void hw_outputs_hush(void) {if(outputs_up)lines_low();}
/* Low before it is anything else: a MOSFET's or a bridge's input, even if a later timer or channel fails. */
static int low_first(int pin) {return gpio_set_level(pin,0)==ESP_OK && gpio_set_pull_mode(pin,GPIO_PULLDOWN_ONLY)==ESP_OK && gpio_set_direction(pin,GPIO_MODE_OUTPUT)==ESP_OK;}

/* The next free PWM channel for a pin, on a timer of its mode; high-speed ones first where the chip has them (but for a
 * servo's: their 50 Hz timer is in the low-speed group). 0, or −1. */
static int next_ch[2],timers[2][4];   /* [high speed][…] */
static int pwm_on(int pin,int fast_ok,int timer_hs,int timer_ls,int bits,int hz,uint32_t duty,int8_t *ch,int8_t *mode) {
  int hs=0;ledc_mode_t m=LEDC_LOW_SPEED_MODE;
#if SOC_LEDC_SUPPORT_HS_MODE
  hs=fast_ok && next_ch[1]<SOC_LEDC_CHANNEL_NUM;
  if(hs)m=LEDC_HIGH_SPEED_MODE;
#else
  (void)fast_ok;
#endif
  const int c=next_ch[hs],timer=hs?timer_hs:timer_ls;if(c>=SOC_LEDC_CHANNEL_NUM)return -1;
  if(!timers[hs][timer]) {
    ledc_timer_config_t tc={.speed_mode=m,.timer_num=(ledc_timer_t)timer,.duty_resolution=(ledc_timer_bit_t)bits,.freq_hz=(uint32_t)hz,.clk_cfg=LEDC_USE_APB_CLK};
    if(ledc_timer_config(&tc)!=ESP_OK)return -1;
    timers[hs][timer]=1;
  }
  ledc_channel_config_t cc={.gpio_num=pin,.speed_mode=m,.channel=(ledc_channel_t)c,.timer_sel=(ledc_timer_t)timer,.duty=duty};
  if(ledc_channel_config(&cc)!=ESP_OK)return -1;
  next_ch[hs]++;*ch=(int8_t)c;if(mode)*mode=(int8_t)m;
  return 0;
}
int hw_outputs_init(const hw_config *c,char *log,int logn) {
  if(outputs_up)stop_outputs();
  outputs_up=0;oc=*c;memset(next_ch,0,sizeof next_ch);memset(timers,0,sizeof timers);
  memset(motor_ch,-1,sizeof motor_ch);memset(servo_ch,-1,sizeof servo_ch);memset(drive_ch,-1,sizeof drive_ch);
  for(int i=0;i<HW_MAX_DRIVES;i++)drive_v[i]=NAN;
  int ne=0,nm=0,ns=0,nb=0,nbus=0;
  for(int i=0;i<HW_MAX_MOTORS;i++)if(c->motor_pin[i]>=0 && c->motor_driver[i] && !low_first(c->motor_pin[i]))goto failed;
  for(int i=0;i<HW_MAX_DRIVES;i++)for(int p=0;p<drive_lines(i);p++)if(!low_first(c->drive_pin[p][i]))goto failed;
  for(int i=0;i<HW_MAX_MOTORS;i++) {
    if(c->motor_pin[i]<0)continue;
    const int brushed=c->motor_driver[i];
    if(pwm_on(c->motor_pin[i],1,brushed?3:0,brushed?3:2,brushed?LEDC_TIMER_10_BIT:LEDC_TIMER_14_BIT,brushed?c->brushed_hz:c->esc_hz,motor_duty(i,0),&motor_ch[i],&motor_mode[i]))goto failed;
    if(brushed)nm++;else ne++;
  }
  for(int j=0;j<HW_MAX_SERVOS;j++) {
    if(c->servo_pin[j]<0)continue;
    if(pwm_on(c->servo_pin[j],0,1,1,LEDC_TIMER_14_BIT,50,servo_start(j),&servo_ch[j],0))goto failed;
    ns++;
  }
  for(int i=0;i<HW_MAX_DRIVES;i++) {
    if(bridge(i))nb++;else if(c->drive_kind[i])nbus++;
    for(int p=0;bridge(i) && p<(c->drive_kind[i]==HW_DRIVE_IN_IN?2:1);p++)
      if(pwm_on(c->drive_pin[p][i],1,3,3,LEDC_TIMER_10_BIT,c->brushed_hz,0,&drive_ch[i][p],&drive_mode[i][p]))goto failed;
  }
  outputs_up=1;
  { int k=snprintf(log,logn,"%d ESCs at %d Hz, %d MOSFETs at %ld Hz (zero when stopped), %d servos",ne,c->esc_hz,nm,(long)c->brushed_hz,ns);
    if(nb && k<logn)k+=snprintf(log+k,logn-k,", %d H-bridges at %ld Hz",nb,(long)c->brushed_hz);
    if(nbus && k<logn)snprintf(log+k,logn-k,", %d motors on a bus",nbus); }
  return 0;
failed:
  lines_low();snprintf(log,logn,"PWM outputs refused: timer/channel/GPIO setup failed; outputs stopped");return -1;
}
static int pwm(int mode,int ch,uint32_t duty) {return ledc_set_duty((ledc_mode_t)mode,(ledc_channel_t)ch,duty)==ESP_OK && ledc_update_duty((ledc_mode_t)mode,(ledc_channel_t)ch)==ESP_OK;}
static int level(int mode,int ch,int up) {return ledc_stop((ledc_mode_t)mode,(ledc_channel_t)ch,(uint32_t)up)==ESP_OK;}
static int write_motor(int i,float t) {return pwm(motor_mode[i],motor_ch[i],motor_duty(i,t));}
/* A bridge at duty v (−1…1), or let go (NaN: every line low). Between the pulses, and at zero, it brakes the motor (its two
 * ends joined: steadier speeds, it stands still) or lets it run on, as the wiring says (drive_brake: 1 between them, 2 at
 * zero, 3 both). With PWM on a line of its own, what happens between the pulses is the chip's. */
static int write_bridge(int i,float v) {
  const int k=oc.drive_kind[i],go=v-v==0,stop=go && (oc.drive_brake[i]&2);
  if(!go)v=0;
  if(v<oc.drive_lo[i])v=oc.drive_lo[i];
  if(v>oc.drive_hi[i])v=oc.drive_hi[i];
  const uint32_t d=(uint32_t)((v<0?-v:v)*1023.0f);const int back=v<0;
  const int8_t *m=drive_mode[i],*ch=drive_ch[i];
  if(k==HW_DRIVE_IN_IN) {   /* (IN1 drives it forward, IN2 back; both high brakes, both low lets go) */
    if(!d)return level(m[0],ch[0],stop) && level(m[1],ch[1],stop);
    if(oc.drive_brake[i]&1)return level(m[back],ch[back],1) && pwm(m[!back],ch[!back],1023-d);
    return level(m[!back],ch[!back],0) && pwm(m[back],ch[back],d);
  }
  if(k==HW_DRIVE_PWM_DIR) {
    if(!d)return level(m[0],ch[0],0);
    return (oc.drive_pin[1][i]<0 || gpio_set_level(oc.drive_pin[1][i],back)==ESP_OK) && pwm(m[0],ch[0],d);
  }
  /* PWM, IN1, IN2: both high under a full PWM brakes, all low lets go */
  if(!d)return gpio_set_level(oc.drive_pin[1][i],stop)==ESP_OK && gpio_set_level(oc.drive_pin[2][i],stop)==ESP_OK && level(m[0],ch[0],stop);
  return gpio_set_level(oc.drive_pin[1][i],!back)==ESP_OK && gpio_set_level(oc.drive_pin[2][i],back)==ESP_OK && pwm(m[0],ch[0],d);
}
/* the runtime's channels: the motors' outputs in order, then the servos', then the drives' */
enum { CH_MOTOR, CH_SERVO, CH_DRIVE };
static int raw_ch(int k,int *what) {
  for(int i=0;i<HW_MAX_MOTORS;i++)if(motor_ch[i]>=0){if(!k--){*what=CH_MOTOR;return i;}}
  for(int j=0;j<HW_MAX_SERVOS;j++)if(servo_ch[j]>=0){if(!k--){*what=CH_SERVO;return j;}}
  for(int i=0;i<HW_MAX_DRIVES;i++)if(oc.drive_kind[i]){if(!k--){*what=CH_DRIVE;return i;}}
  return -1;
}
int hw_outputs_raw_info(float *safe,float *lo,float *hi,uint32_t *may_off,int cap) {
  *may_off=0;if(!outputs_up)return 0;
  int n=0,w;
  for(int k=0;k<cap;k++) {
    int i=raw_ch(k,&w);if(i<0)break;
    if(w==CH_MOTOR && oc.motor_driver[i]){safe[k]=0;lo[k]=0;hi[k]=oc.motor_max_pct[i]*0.01f;}
    else if(w==CH_MOTOR){const float period=1e6f/(float)oc.esc_hz;safe[k]=oc.esc_stop_us>0?oc.esc_stop_us:oc.esc_min_us;lo[k]=500;hi[k]=period-20<2500?period-20:2500;}
    else {
      const int stop=w==CH_SERVO?oc.servo_stop[i]:oc.drive_stop[i];
      if(w==CH_SERVO){safe[k]=oc.servo_center_us[i];lo[k]=500;hi[k]=2500;}else{safe[k]=0;lo[k]=oc.drive_lo[i];hi[k]=oc.drive_hi[i];}
      if(stop==HW_STOP_HOLD)safe[k]=INFINITY;else if(stop==HW_STOP_OFF)safe[k]=NAN;
      *may_off|=1u<<k;
    }
    n++;
  }
  return n;
}
float hw_outputs_drive(int i) {return i>=0 && i<HW_MAX_DRIVES?drive_v[i]:NAN;}
int hw_outputs_raw(const float *v,int n) {
  if(!outputs_up)return -1;
  int w;
  for(int k=0;k<n;k++) {
    int i=raw_ch(k,&w);if(i<0)break;
    int ok=1;
    if(w==CH_MOTOR && oc.motor_driver[i]){float t=v[k]>0?(v[k]<1?v[k]:1):0;const float mx=oc.motor_max_pct[i]*0.01f;if(t>mx)t=mx;ok=pwm(motor_mode[i],motor_ch[i],(uint32_t)(t*1023.0f));}
    else if(w==CH_MOTOR){float us=v[k];const float period=1e6f/(float)oc.esc_hz;if(!(us>=500))us=500;if(us>period-20)us=period-20;ok=pwm(motor_mode[i],motor_ch[i],(uint32_t)(us*oc.esc_hz*16384.0f/1e6f));}
    else if(w==CH_SERVO){float us=v[k];if(us!=us)ok=pwm(LEDC_LOW_SPEED_MODE,servo_ch[i],0);else{if(!(us>=500))us=500;if(us>2500)us=2500;ok=pwm(LEDC_LOW_SPEED_MODE,servo_ch[i],servo_duty(us));}}
    else {const float x=v[k];drive_v[i]=x-x==0?x<oc.drive_lo[i]?oc.drive_lo[i]:x>oc.drive_hi[i]?oc.drive_hi[i]:x:NAN;if(bridge(i))ok=write_bridge(i,x);}
    if(!ok){stop_outputs();return -1;}
  }
  return 0;
}
void hw_outputs_safe(void) {
  if(!outputs_up)return;
  for(int i=0;i<HW_MAX_MOTORS;i++)if(motor_ch[i]>=0 && !write_motor(i,0)){stop_outputs();return;}
  for(int i=0;i<HW_MAX_DRIVES;i++) {
    if(oc.drive_kind[i])drive_stops(i);
    if(bridge(i) && !write_bridge(i,drive_v[i])){stop_outputs();return;}
  }
}
