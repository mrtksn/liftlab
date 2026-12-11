'use strict';
let HW_UI={open:new Set(),drafts:new Map()};
function hardwareSelect(label,id,options,value,change) {
  return UI.choice({label,id,options,value,onChange:change,commit:true});
}
function hardwareField(label,control){return UI.field({label,class:'hw-field'},control);}
function hardwareNumber(label,value,change,min,max) {
  const inp=UI.input({type:'number','aria-label':label,value:String(value),min,max});
  inp.addEventListener('change',()=>{const v=Number(inp.value);if(Number.isFinite(v))change(v);});return hardwareField(label,inp);
}
function hardwareText(label,value,change){const inp=UI.input({type:'text','aria-label':label,value});inp.addEventListener('change',()=>change(inp.value.trim()));return hardwareField(label,inp);}
// Another flow sensor, or its own program set otherwise: what Calibration measured of it no longer holds
const FLOW_UNMEASURED={flowScale:undefined,flowMirror:undefined,turnAt:undefined};
function hardwareDetails(key,title,...children){const d=UI.details({title,class:'hw-advanced',open:HW_UI.open.has(key),onToggle:open=>{if(open)HW_UI.open.add(key);else HW_UI.open.delete(key);}},...children);const board=/^(?:timing|driver)(\d+)$/.exec(key);if(board)d.dataset.hwBoard=board[1];return d;}
function hardwareCard(name,kind,connection,board,...children){return UI.card({class:'hw-device'},el('div',{class:'hw-device-title'},el('b',{text:name}),el('span',{class:'hw-kind',text:kind})),board,hardwareField('Connection',el('span',{class:'hw-connection',text:connection})),...children);}
// The flight board's ESC configuration: what its PWM ESC outputs send. A preset fills the fields; editing one makes
// it custom. The readout gives each pulse as a duty cycle too, as a scope or a logic analyser shows it.
function escConfigCard(C,b,editBoard){
  const bus=hardwareBus(C,b),key=escPresetOf(bus),P=ESC_PRESETS[key];
  const set=(patch,k)=>editBoard(b,patch,k);
  const type=hardwareField('ESC type',hardwareSelect('ESC type','hw-esc-type-'+b.id,[...Object.entries(ESC_PRESETS).map(([k,p])=>[k,p.label]),['custom','Custom']],key,v=>{if(ESC_PRESETS[v]){set(Object.fromEntries(ESC_FIELDS.map(f=>[f,ESC_PRESETS[v][f]])),'escType');}}));
  const num=(k,label,min,max)=>hardwareNumber(label.charAt(0).toUpperCase()+label.slice(1),bus[k],v=>set({[k]:v},k),min,max);
  const duty=us=>escDutyPct(us,bus.escHz).toFixed(1)+'%',cells=bus.escCellsMin===bus.escCellsMax?bus.escCellsMin+'S':bus.escCellsMin+'–'+bus.escCellsMax+'S';
  const volts=(3.0*bus.escCellsMin).toFixed(1)+'–'+(4.2*bus.escCellsMax).toFixed(1)+' V',batt=typeof battCfg==='function'?battCfg().cells:null;
  const card=UI.card({class:'hw-device hw-esc'},el('div',{class:'hw-device-title'},el('b',{text:'ESC configuration'}),el('span',{class:'hw-kind',text:b.name})),
    el('p',{class:'hint',text:'Every motor on '+b.name+' with the PWM ESC driver gets this signal: one timer drives them all.'}),type,
    el('div',{class:'hw-fields'},num('escHz','signal frequency (Hz)',50,490),num('escStop','stop pulse (µs, 0: none)',0,2000),num('escMin','start pulse at zero throttle (µs)',800,2200),num('escMax','full-throttle pulse (µs)',800,2200),
      num('escCellsMin','fewest cells (S)',1,14),num('escCellsMax','most cells (S)',1,14)),
    el('p',{class:'hint',text:'Period '+(1e6/bus.escHz).toFixed(0)+' µs. '+(bus.escStop>0?'Stopped: '+bus.escStop+' µs ('+duty(bus.escStop)+' duty). ':'Stopped: the start pulse. ')+'Throttle 0→100%: '+bus.escMin+'→'+bus.escMax+' µs ('+duty(bus.escMin)+'→'+duty(bus.escMax)+'). Pulses longer than the period minus 100 µs are refused.'}),
    el('p',{class:'hint',text:'Power: '+cells+' ('+volts+')'+(batt?' · the battery is '+batt+'S'+(batt<bus.escCellsMin||batt>bus.escCellsMax?', outside this range':''):'')+'. The signal is 3.3 V logic; check the ESC accepts it, and share ground.'}));
  if(P&&P.note)card.append(el('p',{class:'hint',text:P.note}));
  card.dataset.hwBoard=b.id;return card;
}
function hardwareBoardCard(b,...args){const card=hardwareCard(...args);card.dataset.hwBoard=b.id;return card;}
// The wiring overview: each board's drawing first (the pins as they sit on its headers, each labelled with what it goes
// to); a toggle switches to the connection list. The choice lasts while the page is open.
function renderWiringOverview(C){
  const data=hardwareOverview(C,cfg.comps),section=el('div',{class:'hw-group hw-overview',id:'wiringOverview'});
  const bs=typeof boardPinoutView==='function'?C.boards.filter(b=>boardModel(C,b)):[];
  const drawings=el('div',{class:'hw-overview-view'}),list=el('div',{class:'hw-overview-view'});
  if(bs.length){drawings.append(el('p',{class:'hint',text:'Select a wired GPIO or its label to move the connection. Power, ground and fixed ports stay in place. A board\'s model and pinout are set (and editable) in its settings: Computers → the board → Board & pinout. The 3D view draws the same pins on each board.'}));for(const b of bs)drawings.append(boardPinoutView(C,b));drawings.append(pinoutLegend());}
  list.append(el('p',{class:'hint',text:'Your connection list, grouped by board. GPIO numbers use the chip’s GPIO names'+(bs.length?'; the drawings show where they are on the headers':'')+'.'}));
  for(const g of [...data.groups.filter(g=>g.id==='ground'),...data.groups.filter(g=>g.id!=='ground'),...(data.unassigned.length?[{name:'Unassigned devices',kind:'',rows:data.unassigned}]:[])]){
    const card=UI.card({class:'hw-device'},el('div',{class:'hw-device-title'},el('b',{text:g.name}),el('span',{class:'hw-kind',text:BOARD_KINDS[g.kind]?.label||g.kind}))),dl=el('dl',{class:'hw-wire-list'});
    for(const r of g.rows){
      const detail=el('dd',{},el('span',{text:r.connection}),el('small',{text:r.note}));
      const edits=el('div',{class:'gpio-list-edits'});
      for(const key of r.pinKeys||[]){
        const field=gpioFields.get((r.pinBoard??g.id)+'/'+key);
        if(!field)continue;
        const signal=({sda:'SDA',scl:'SCL',fcLinkTx:'TX',fcLinkRx:'RX'})[key];
        edits.append(el('button',{type:'button',class:'btn sm',text:'Edit '+(signal||gpioName(field.value)),
          title:field.label,'aria-haspopup':'dialog',onclick:()=>openGpioPicker(field)}));
      }
      if(edits.childElementCount)detail.append(edits);
      dl.append(el('dt',{text:r.device}),detail);
    }
    card.append(g.rows.length?dl:el('p',{class:'hint',text:'No device connections assigned.'}));list.append(card);
  }
  const head=el('div',{class:'hw-overview-head'},el('h3',{text:'Wiring overview'}));
  if(bs.length){
    const show=v=>{HW_UI.wiringView=v;drawings.hidden=v!=='drawings';list.hidden=v!=='list';btns.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.view===v)));};
    const btns=[['drawings','Diagrams'],['list','List']].map(([v,t])=>UI.button({class:'btn sm','data-view':v,text:t,onclick:()=>show(v)}));
    head.append(el('div',{class:'hw-view-toggle',role:'group','aria-label':'Show the wiring as'},...btns));section.append(head,drawings,list);show(HW_UI.wiringView==='list'?'list':'drawings');
  }else section.append(head,list);
  section.append(el('p',{class:'hint',text:'Power: connect each module to its specified supply and share signal GND. Motors take power through their ESC or MOSFET stage; servos need a suitable supply. Battery sensing uses a resistor divider. Check module pinouts and the wiring checks below before installation.'}));
  return section;
}
function renderHardware() {
  const box=$('#hardwareRows');if(!box)return;box.textContent='';for(const host of [$('#computerDlgBody'),$('#compDetailBody')])host?.querySelectorAll('[data-hw-part],[data-hw-board],[data-hw-role],#hardwareReport').forEach(n=>n.remove());
  const C=computers(),parts=cfg.comps.filter(c=>['motor','joint','sensor','latch'].includes(c.type));
  // The complete overview is opened on demand from Computers.
  const pinsFor=b=>ESP_PROFILES[b.kind]?ESP_PROFILES[b.kind].pins:PI_GPIO_PINS;
  gpioFields.clear();
  const editBoard=(b,patch,key)=>editWiring(w=>{w.boards[b.id]={...hardwareBus(computers(),b),...patch};},b.id+key);
  // The ESP bus is reserved even before a sensor card exists.
  for(const b of C.boards.filter(b=>ESP_PROFILES[b.kind])){
    for(const key of ['sda','scl'])gpioFields.set(b.id+'/'+key,{
      board:b.id,key,label:'I²C '+key.toUpperCase(),value:hardwareBus(C,b)[key],pins:pinsFor(b)
    });
  }
  const sensorBusFields=(b,c)=>{
    const bus=hardwareBus(C,b);
    return el('div',{class:'hw-fields'},...['sda','scl'].map(key=>pinPicker(b,c.name+' '+key.toUpperCase()+' GPIO','hw-'+key+'-'+c.id,bus[key],key,pinsFor(b))));
  };
  const group=(title,description)=>{const node=el('div',{class:'hw-group'},el('h3',{text:title}),el('p',{class:'hint',text:description}));box.append(node);return node;};
  const outputs=group('Motors & servos','Choose the board, motor driver and signal GPIO. Motor power comes through an ESC or MOSFET stage; servos use a PWM signal.');
  const sensors=group('Sensors','Choose a device driver, then wire the pins shown. I²C sensors on one board share SDA and SCL; each needs its own address.');
  const core=C.boards.find(b=>b.tasks.includes('core'));
  if(core&&ESP_PROFILES[core.kind]&&parts.some(c=>c.type==='motor'&&partWiring(c).driver==='pwm'))outputs.append(escConfigCard(C,core,editBoard));
  if(core)sensors.append(UI.button({class:'btn hw-preset-btn',type:'button',id:'hw-10dof-'+core.id,text:'Use 10DOF module: MPU6050 + BMP180 + HMC5883L',onclick:()=>use10Dof(core)}));
  let cargo=null;
  for(const c of parts){
    const p=partWiring(c),owner=hardwareOwner(C,c),saved=C.wiring?.parts?.[c.id]||{};
    const update=patch=>editWiring(w=>{w.parts[c.id]={...w.parts[c.id],...patch};},c.id);
    const task=c.type==='latch'?'cargo':c.type==='sensor'&&['fix','flow'].includes(c.kind)?'navigation':'flight control';
    const automatic=!Object.hasOwn(saved,'board');
    const tof=c.type==='sensor'&&c.kind==='tof';
    const boards=tof?C.boards.filter(b=>b===owner||tofBoardSupported(b)):C.boards;
    const board=hardwareField('Board',hardwareSelect(c.name+' board','hw-board-'+c.id,[['auto','Automatic — '+task+' board'],['off','No board (off)'],...boards.map(b=>[b.id,b.name])],automatic?'auto':(saved.board??'off'),v=>{
      if(v==='auto')editWiring(w=>{const q={...w.parts[c.id]};delete q.board;delete q.pin;w.parts[c.id]=q;},c.id);
      else update({board:v==='off'?null:Number(v),...(c.type==='sensor'?{}:{pin:-1})});
    }));
    if(automatic)board.append(el('span',{class:'hint',text:(owner?'Currently uses '+owner.name+'.':'No board has the '+task+' task assigned.')+' Changes automatically when you move the '+task+' task to another board.'}));
    if(c.type==='motor'||c.type==='joint'){
      const brushed=c.type==='motor'&&p.driver==='brushed';
      const bus=owner&&hardwareBus(C,owner),card=hardwareCard(c.name,c.type==='motor'?'Motor':'Servo',c.type==='motor'?(brushed?'Duty PWM · active-high MOSFET':'PWM ESC signal'):'PWM servo · 50 Hz',board);
      if(c.type==='motor')card.append(hardwareField('Motor driver',hardwareSelect(c.name+' motor driver','hw-motor-driver-'+c.id,[['pwm','PWM ESC'],['brushed','Brushed motor · MOSFET']],p.driver,v=>update({driver:v}))));
      if(owner)card.append(pinPicker(owner,c.name+(brushed?' gate GPIO':' signal GPIO'),'hw-pin-'+c.id,p.pin,'part'+c.id,pinsFor(owner)));
      if(brushed&&bus)card.append(hardwareNumber(c.name+' PWM frequency (Hz)',bus.brushedHz,v=>editBoard(owner,{brushedHz:v},'brushedHz'),1000,30000),hardwareNumber(c.name+' maximum duty (%)',p.maxDuty??100,v=>update({maxDuty:v}),1,100),el('p',{class:'hint',text:'Frequency is shared by MOSFET motors on this board. Active-high, one direction; zero duty when stopped. Use an external gate pulldown and a suitable MOSFET power stage with flyback protection. Set the motor’s thrust/response in Airframe.'}));
      if(c.type==='motor'&&!brushed&&bus){const k=escPresetOf(bus);card.append(el('p',{class:'hint',text:(k==='custom'?'Custom ESC':ESC_PRESETS[k].label.split(' · ')[0])+' · '+escSummary(bus)+' · set in '+owner.name+' · ESC configuration'}));}
      if(c.type==='joint')card.append(hardwareDetails('servo'+c.id,'Pulse calibration',hardwareNumber(c.name+' centre µs',saved.center??1500,v=>update({center:v}),800,2200),hardwareNumber(c.name+' µs/radian',saved.usPerRad??(500/(Math.PI/4)),v=>update({usPerRad:v}),-2000,2000)));
      card.dataset.hwPart=c.id;outputs.append(card);continue;
    }
    if(c.type==='latch'){
      cargo||=group('Cargo latches','A Pi can drive a servo latch with PWM or a switched latch with a digital GPIO. Set the cargo task to that Pi.');
      const card=hardwareCard(c.name,'Latch',p.driver==='pwm'?'PWM servo · 50 Hz':'Digital on/off · high = closed',board,
        hardwareField('Driver',hardwareSelect(c.name+' latch driver','hw-driver-'+c.id,[['pwm','PWM servo'],['gpio','Digital on/off']],p.driver,v=>update({driver:v,pin:v==='pwm'?18:-1}))));
      if(owner)card.append(pinPicker(owner,c.name+' signal GPIO','hw-pin-'+c.id,p.pin,'part'+c.id,p.driver==='pwm'?[18,19]:pinsFor(owner)));
      card.append(el('p',{class:'hint',text:owner?.kind.startsWith('pi')?'PWM GPIO 18/19 uses Pi hardware PWM. Digital outputs control an external latch driver.':'Real latch drivers currently run on a Pi.'}));card.dataset.hwPart=c.id;cargo.append(card);continue;
    }
    const defs=DEVICE_PROFILES[c.kind],def=defs[p.driver],i2c=I2C_SENSOR_KINDS.includes(c.kind),custom=p.driver==='custom';
    const card=hardwareCard(c.name,SENSOR_KINDS[c.kind],i2c?'I²C · SDA + SCL':c.kind==='fix'?(p.port==='/dev/serial0'?'UART NMEA · Pi GPIO 14/15':'Serial NMEA · USB adapter'):c.kind==='flow'&&p.driver==='picam'?'Pi camera (CSI) · dfb_flow':'Simulation only',board,
      hardwareField('Device / driver',hardwareSelect(c.name+' device','hw-driver-'+c.id,Object.entries(defs).map(([k,d])=>[k,d.label]),p.driver,v=>update({...(c.kind==='flow'?FLOW_UNMEASURED:{}),driver:v,address:v==='custom'?(p.address||({imu:0x68,baro:0x77,mag:0x1e}[c.kind])):defs[v].addresses[0]||0}))));
    if(i2c&&owner){
      card.append(sensorBusFields(owner,c),el('p',{class:'hint',text:'Shared with all I²C sensors on '+owner.name+'. Changing either pin updates the whole bus.'}));
      if(def.addresses.length)card.append(hardwareField('I²C address',hardwareSelect(c.name+' I2C address','hw-address-'+c.id,def.addresses.map(a=>[a,a?'0x'+a.toString(16):'Auto address']),p.address,v=>update({address:Number(v)}))));
      if(tof&&owner.kind.startsWith('pi'))card.append(el('p',{class:'hint',text:owner.tasks.includes('nav')?'The Pi\'s software reads it, 10 times a second: the height above the ground for the navigation, beside the optical-flow camera when there is one (mount it alongside, looking down). The barometer\'s offset is learned from it; above its 2.5 m reach the barometer carries on.':'Pi software reads the rangefinder over I²C. Put it on the Pi with the navigation for the flight estimator to use it.'}));
      card.append(el('p',{class:'hint',text:c.kind==='tof'?'Connect GND and power. Use a bidirectional level shifter if the sensor side uses 5 V I²C pull-ups.':'Connect sensor GND to board GND. Use the module’s specified supply and 3.3 V logic.'}));
    }
    if(c.kind==='fix')card.append(hardwareText(c.name+' serial port',saved.port||'/dev/ttyUSB0',v=>update({port:v})),el('p',{class:'hint',text:saved.port==='/dev/serial0'?'GPS TX → Pi GPIO 15 (RX), GPS RX ← GPIO 14 (TX), share GND. The flight link must use another port.':'GPS TX → USB adapter RX; GPS RX ← adapter TX (if needed); share GND. A USB adapter uses no Pi GPIO. Use /dev/serial0 for the fixed GPIO 14/15 UART.'}));
    if(c.kind==='flow'&&p.driver!=='picam')card.append(el('p',{class:'hint',text:'Simulated only. A Raspberry Pi camera looking down (CSI) is the real one: choose Pi camera.'}));
    if(c.kind==='flow'&&p.driver==='picam')card.append(hardwareDetails('flowcam'+c.id,'Camera and lens',
      hardwareNumber(c.name+' radians per pixel',saved.radPx??0.004,v=>update({radPx:v,...FLOW_UNMEASURED}),0.0002,0.05),
      hardwareField('Picture mirrored',hardwareSelect(c.name+' mirrored','hw-mirror-'+c.id,[['0','No'],['1','Yes (left–right)']],String(saved.mirror?1:0),v=>update({mirror:v==='1',...FLOW_UNMEASURED}))),
      hardwareNumber(c.name+' frames a second',saved.fps??30,v=>update({fps:v}),5,90),
      el('p',{class:'hint',text:'The Pi\'s software takes one reading from each camera frame. Calibration measures how it is turned and puts its readings right, so these can stay as they are; changing one means measuring again. A downward rangefinder (TOF250) on this Pi gives the height.'})));
    if(c.kind==='flow'&&def.id>0)card.append(UI.button({class:'btn sm',type:'button',text:'Measure it: Calibration',title:'Computers → Calibration: how the sensor is turned, whether it reads mirrored or to another scale',onclick:()=>calOpen('flowCalFold')}));
    if(c.kind==='imu'&&owner&&ESP_PROFILES[owner.kind]){
      const lv=saved.level==null||saved.level==='boot'?'boot':saved.level==='off'?'off':'trim';
      const box=hardwareDetails('level'+c.id,'Level',hardwareField('Which way is level',hardwareSelect(c.name+' level','hw-level-'+c.id,[['boot','As it sits at power-up (keep it level and still then)'],['off','The mount as set in Airframe'],['trim','A fixed trim (to start on a slope)']],lv,v=>update({level:v==='trim'?(lv==='trim'?saved.level:'0,0'):v}))));
      if(lv==='trim')box.append(hardwareText('Level trim: roll,pitch (°)',saved.level,v=>update({level:v})));
      box.append(el('p',{class:'hint',text:lv==='boot'?'At power-up the flight controller measures the gyro’s offset and takes the way it sits as level: a sensor fitted tilted, even on its edge, is trimmed out. Start it on a level surface.':lv==='off'?'Level is what the IMU mount in Airframe says; a sensor fitted tilted shows as a tilt.':'What a level drone reads, in degrees: the flight controller reports it after `level` (the drone card’s Level here, the Pi panel’s L key), to keep for a start on a slope.'}));
      box.append(hardwareNumber('Board turned about straight up (°)',saved.levelYaw??0,v=>update({levelYaw:v}),-180,180),el('p',{class:'hint',text:'Gravity says which way is up, not which way the board faces: tilt the drone by hand with LiftLab connected: the 3D view should tilt the same way. If roll and pitch swap, set 90 or −90 here (level_yaw=); if both turn the wrong way, 180. 0: as the airframe’s IMU mount says.'}));
      card.append(box);
      // the IMU's calibration (acc_bias=, acc_scale=, gyro_bias=): Computers → Calibration measures it
      const k=saved.cal, ok=sensorCalOk(k), f3=(a,m,d)=>a.map(x=>(x*m).toFixed(d)).join(', ');
      const cbox=hardwareDetails('imucal'+c.id,'Calibration'+(ok?' · measured':''),el('p',{class:'hint',text:ok?`Measured ${k.at?new Date(k.at).toLocaleString():''}${k.fitted?'':' (one gain for all three axes)'}. Offsets ${f3(k.accBias,1000/G,0)} mg, gains ${f3(k.accScale,1,4)}, gyro offset ${f3(k.gyroBias,R2D,2)} °/s, in the board’s own axes.`:'Not calibrated: at power-up the flight controller measures the gyro’s offset and a gain that makes the accelerometer read 1 g lying still. Calibration (in this tab) measures the offsets and gains, and which way the board sits.'}));
      if(saved.cal)cbox.append(UI.button({class:'btn sm',type:'button',text:'Clear calibration',title:'Forget the measured offsets and gains (the mount in Airframe stays)',onclick:()=>update({cal:undefined})}));
      card.append(cbox);
      card.append(UI.button({class:'btn sm',type:'button',text:'Measure it: Calibration',title:'Computers → Calibration: which way the board sits, its offsets and gains',onclick:()=>calOpen('sensorCalFold')}));
      // the IMU's supply on a GPIO (imu_power=): a chip latched up by a spike answers nothing until its power goes
      const pw=Number.isInteger(saved.powerPin)?saved.powerPin:-1;
      const pbox=hardwareDetails('imupow'+c.id,'Power switch',pinPicker(owner,c.name+' power GPIO','hw-imupow-'+c.id,pw,'imupow'+c.id,pinsFor(owner)));
      if(pw>=0)pbox.append(hardwareField('What the pin drives',hardwareSelect(c.name+' power switch','hw-imupowlvl-'+c.id,[[1,'The module’s VCC, straight from the pin (on while high)'],[0,'A P-MOSFET’s gate (on while low)']],saved.powerLevel===0?0:1,v=>update({powerLevel:Number(v)}))));
      pbox.append(el('p',{class:'hint',text:'Optional. An IMU knocked out by a voltage spike (motors starting) can stop answering until its power is taken away. With its power on a GPIO, the flight controller switches it off and on when nothing else brings it back, and at every start. A GY-521/GY-87 draws a few mA: its VCC can come straight from the pin. Sensors sharing the module’s supply restart with it.'}));
      card.append(pbox);
    }
    if(c.kind==='mag'&&p.driver!=='none')card.append(hardwareDetails('mag'+c.id,'Compass calibration',hardwareText('Compass offsets (µT)',saved.bias||'0,0,0',v=>update({bias:v})),hardwareText('Compass scale XYZ',saved.scale||'1,1,1',v=>update({scale:v})),el('p',{class:'hint',text:'Three comma-separated values, X,Y,Z. Set orientation in Airframe.'})));
    if(custom&&owner)card.append(UI.button({class:'btn',type:'button',text:'Edit C driver for '+owner.name,onclick:()=>{openComputerView({kind:'board',id:owner.id});const d=$('#hw-editor-'+owner.id);if(d){d.open=true;HW_UI.open.add('driver'+owner.id);$('#hw-code-'+owner.id).focus();}}}));
    card.dataset.hwPart=c.id;sensors.append(card);
  }
  const auxiliary=group('Power & radio','These connections belong to the board running the corresponding task. Settings are included when installing the design.');
  if(core&&ESP_PROFILES[core.kind]){
    const bus=hardwareBus(C,core),battery=motorPack(C,cfg.comps)||cfg.comps.find(c=>c.battery);
    auxiliary.append(hardwareBoardCard(core,battery?.name?battery.name+' voltage':'Battery voltage','Voltage sensor','Analog ADC · resistor divider',el('p',{class:'hw-owner',text:'Board: '+core.name}),
      pinPicker(core,'Battery ADC GPIO','hw-battery-'+core.id,bus.batteryPin,'battery',ESP_PROFILES[core.kind].adc),
      hardwareDetails('battery'+core.id,'Voltage divider',hardwareNumber('Battery divider ratio',bus.batteryDivider,v=>editBoard(core,{batteryDivider:v},'divider'),1,30),el('p',{class:'hint',text:'Ratio = battery voltage / voltage at the ADC pin. Connect the pack through a suitable resistor divider, never directly to a GPIO.'}))));
    auxiliary.lastChild.dataset.hwRole='battery';
    const P2=sensedPack2(C,cfg.comps);
    if(P2||bus.batteryPin2>=0){   // a second pack (one for the boards): its voltage on an ADC pin of its own, reported only
      auxiliary.append(hardwareBoardCard(core,(P2?P2.name:'Second pack')+' voltage','Voltage sensor','Analog ADC · resistor divider',el('p',{class:'hw-owner',text:'Board: '+core.name}),
        pinPicker(core,'Second pack ADC GPIO','hw-battery2-'+core.id,bus.batteryPin2??-1,'battery2',ESP_PROFILES[core.kind].adc),
        hardwareDetails('battery2'+core.id,'Voltage divider',hardwareNumber('Second pack divider ratio',bus.batteryDivider2,v=>editBoard(core,{batteryDivider2:v},'divider2'),1,30),el('p',{class:'hint',text:'Ratio = pack voltage / voltage at the ADC pin: 2 (two equal resistors) suits a 1S pack. The flight controller reports this pack\'s voltage in the telemetry (battery2=, flight firmware with wiring version 15); its sag correction and arming check stay on the motors\' pack.'}))));
      auxiliary.lastChild.dataset.hwRole='battery';
    }
    {   // a power monitor (INA219 / INA226 / INA3221) on the sensors' I²C bus: each channel a source's voltage and current
      const M=powerMonitor(C,cfg.comps),chip=bus.pmonChip||'',def=PMON_CHIPS[chip],srcs=powerSources(C,cfg.comps);
      const chs=()=>Array.from({length:3},(_,k)=>({...((hardwareBus(computers(),core).pmonCh||[])[k]||{})}));   // (as saved now: another field may have changed since this card was drawn)
      const setCh=(k,patch)=>{const a=chs();a[k]={...a[k],...patch};editBoard(core,{pmonCh:a},'pmonCh'+k);};
      const kids=[el('p',{class:'hw-owner',text:'Board: '+core.name}),
        hardwareField('Chip',hardwareSelect('Power monitor chip','hw-pmon-chip-'+core.id,[['','None'],...Object.entries(PMON_CHIPS).map(([k,d])=>[k,d.label])],chip,v=>editBoard(core,{pmonChip:v,...(PMON_CHIPS[v]&&!PMON_CHIPS[v].addresses.includes(bus.pmonAddress)?{pmonAddress:PMON_CHIPS[v].addresses[0]}:{})},'pmonChip')))];
      if(def&&M){
        kids.push(hardwareField('I²C address',hardwareSelect('Power monitor I2C address','hw-pmon-addr-'+core.id,def.addresses.map(a=>[a,'0x'+a.toString(16)+(def.a0?' (A0 → '+def.a0[a-0x40]+')':'')]),M.address,v=>editBoard(core,{pmonAddress:Number(v)},'pmonAddress'))));
        for(const ch of M.channels){
          const box=el('div',{class:'hw-fields'});
          box.append(hardwareField('Channel '+(ch.k+1)+' watches',hardwareSelect('Power monitor channel '+(ch.k+1)+' source','hw-pmon-src-'+core.id+'-'+ch.k,[['','Nothing'],...srcs.map(s2=>[String(s2.id),s2.name])],ch.src?String(ch.src.id):'',v=>setCh(ch.k,{source:v===''?'':(srcs.find(s2=>String(s2.id)===v)||{}).id??v}))));
          if(ch.src)box.append(hardwareNumber('Channel '+(ch.k+1)+' shunt (Ω)',ch.shunt,v=>setCh(ch.k,{shunt:v}),0.0001,10));
          kids.push(box);
          if(ch.src)kids.push(el('p',{class:'hint',text:'Reads up to '+ch.maxA.toFixed(1)+' A ('+def.shuntV*1000+' mV across '+(+(ch.shunt*1000).toPrecision(3))+' mΩ). '+(ch.use===1?'The flight controller\'s battery voltage when the battery ADC has no pin, and the current in its battery telemetry.':ch.use===2?'The second pack\'s voltage when its ADC has no pin.':'Reported only.')}));
        }
        kids.push(el('p',{class:'hint',text:'VS → 3.3 V, GND → GND, SDA → GPIO '+bus.sda+', SCL → GPIO '+bus.scl+' (shared with the sensors). Each channel sits in its source\'s + lead: the source + → IN+, IN− → what it powers; the source\'s − stays on the common ground. Flight firmware with wiring version 18; the readings come down in the telemetry, on the Pi ("power"), and on the board\'s console ("power").'}));
      } else kids.push(el('p',{class:'hint',text:'An INA219, INA226 or INA3221 on the I²C bus measures each pack\'s voltage and current through a shunt resistor in its + lead, and counts the charge used.'}));
      auxiliary.append(hardwareBoardCard(core,'Power monitor','Current and voltage','I²C · SDA + SCL',...kids));
      auxiliary.lastChild.dataset.hwRole='pmon';
    }
  }
  for(const b of C.boards.filter(b=>b.kind.startsWith('pi'))){
    const bus=hardwareBus(C,b),mqtt=bus.linkTransport==='mqtt',coreB=C.boards.find(x=>x.tasks.includes('core')),coreBus=coreB&&hardwareBus(C,coreB);
    const transport=hardwareField('Transport',hardwareSelect(b.name+' flight link transport','hw-link-tr-'+b.id,Object.entries(LINK_TRANSPORTS),bus.linkTransport,v=>editBoard(b,{linkTransport:v},'linkTransport')));
    const kids=[el('p',{class:'hw-owner',text:'Board: '+b.name}),transport];
    if(!mqtt){
      kids.push(hardwareText(b.name+' flight link serial port',bus.linkPort||'/dev/serial0',v=>editBoard(b,{linkPort:v},'link')),el('p',{class:'hint',text:'GPIO UART: Pi TX 14 → ESP RX; Pi RX 15 ← ESP TX; share GND. Use a USB serial path to free these Pi pins.'}));
      const cp=coreB&&ESP_PROFILES[coreB.kind];
      if(cp){   // the flight controller's end: UART0 (the USB port's fixed pins) or a UART of its own on pins picked to be close
        const fl=fcLinkPins(C,coreB),used=new Set(hardwarePinClaims(C,cfg.comps,coreB).filter(x=>!['fcLinkTx','fcLinkRx'].includes(x.key)).map(x=>x.pin));
        const pick=()=>{const tx=cp.pins.find(p=>!used.has(p)),ins=hardwareInputPins(coreB.kind),rx=[...ins.filter(p=>!cp.pins.includes(p)),...ins].find(p=>!used.has(p)&&p!==tx);return {fcLinkTx:tx??-1,fcLinkRx:rx??-1};};
        if(cp.linkUart){
          kids.push(hardwareField(coreB.name+'’s end',hardwareSelect(coreB.name+' link UART','hw-fclink-'+coreB.id,[['usb','UART0, shared with the USB port · GPIO '+cp.link[0]+' (TX), '+cp.link[1]+' (RX)'],['own','Pins of its own (UART1) · USB stays free']],fl.own?'own':'usb',v=>editBoard(coreB,v==='own'?{...pick(),fcLinkReset:false}:{fcLinkTx:-1,fcLinkRx:-1,fcLinkReset:true},'fcLink'))));
          if(fl.own)kids.push(pinPicker(coreB,coreB.name+' TX GPIO (→ '+b.name+' GPIO 15, RX)','hw-fclink-tx-'+coreB.id,fl.tx,'fcLinkTx',cp.pins),
            pinPicker(coreB,coreB.name+' RX GPIO (← '+b.name+' GPIO 14, TX)','hw-fclink-rx-'+coreB.id,fl.rx,'fcLinkRx',hardwareInputPins(coreB.kind)));
          kids.push(el('p',{class:'hint',text:fl.own?'Pick the GPIOs nearest the Pi\'s pins 8 and 10 to keep the wires short. Any free output works for TX; RX can also be an input-only pin ('+(coreB.kind==='esp32'?'34–39':'none on this chip')+'). Programs come this way; USB keeps the console, settings and the airframe. Needs flight firmware with link_uart (newer than 0df6c14).':'UART0 is also the USB port: unplug USB while the Pi talks to it, or give the link pins of its own.'}));
        }else kids.push(el('p',{class:'hint',text:cp.label+' has no spare UART: the link uses UART0, GPIO '+cp.link[0]+' (TX) and '+cp.link[1]+' (RX), shared with USB.'}));
      }
    }
    else {
      if(b.kind==='pizero'){const id='hw-net-'+b.id,i=UI.input({type:'checkbox',id});i.checked=!!bus.net;i.addEventListener('change',()=>editBoard(b,{net:i.checked},'net'));kids.push(el('label',{class:'check',for:id},i,'This Pi has a network (a Zero W, or a USB Wi-Fi or Ethernet adapter)'));}
      kids.push(hardwareField('Broker runs',hardwareSelect(b.name+' MQTT broker place','hw-mq-where-'+b.id,[['here','On this Pi (mosquitto): one Wi-Fi hop'],['elsewhere','Elsewhere on the network: two hops']],bus.mqttBroker,v=>editBoard(b,{mqttBroker:v},'mqttBroker'))),
        hardwareText('Broker address',bus.mqttHost,v=>editBoard(b,{mqttHost:v},'mqttHost')),hardwareNumber('Broker port',bus.mqttPort,v=>editBoard(b,{mqttPort:v},'mqttPort'),1,65535),
        hardwareText('Topic prefix',bus.mqttPrefix,v=>editBoard(b,{mqttPrefix:v},'mqttPrefix')));
      if(coreB&&ESP_PROFILES[coreB.kind])kids.push(hardwareText(coreB.name+' Wi-Fi network (name)',coreBus.wifiSsid,v=>editBoard(coreB,{wifiSsid:v},'wifiSsid')));
      kids.push(el('p',{class:'hint',text:'Frames go as MQTT messages on '+(bus.mqttPrefix||'PREFIX')+'/link/to-fc and '+(bus.mqttPrefix||'PREFIX')+'/link/from-fc, one frame each: any MQTT tool can watch them. '+(coreB?coreB.name:'The flight controller')+' joins the network as a station and keeps its UART for USB; set its password once in its console (wifi=SSID,PASSWORD). The broker\'s address is the one the flight controller reaches it at (the Pi\'s own when it runs the broker).'}));
    }
    auxiliary.append(hardwareBoardCard(b,'Flight-controller link','Board link',mqtt?'MQTT · '+mqttLinkUrl(C,b):(!bus.linkPort||bus.linkPort==='/dev/serial0')?'UART · Pi TX GPIO 14 / RX GPIO 15':'USB serial · no Pi GPIO',...kids));auxiliary.lastChild.dataset.hwRole='link-'+b.id;
  }
  const radio=C.boards.find(b=>b.tasks.includes('tlm'));
  // the link's card (r: radioCfg, or the second link's, radioCfg2): what it needs wired, its picker
  const radioCard=(r,second)=>{
    const rk=r.kind;
    // the link itself is picked here as on the Ground tab (both ends switch at once); the card shows what it needs wired
    const pick=second?hardwareSelect('Second link','hw-link2-'+radio.id,[['','None'],...RADIO_KINDS.filter(k=>RADIO_LINKS[k]&&k!==radioCfg.kind).map(k=>[k,RADIO_LINKS[k].label])],radioTwo()?radioCfg2.kind:'',v=>{if(v===radioCfg2.kind)return;radioCfg2.kind=v;save();boardsRadioCfg2();if(typeof renderGs==='function'){GS_UI.kindShown=null;renderGs(true);}renderComputers(true);})
      :hardwareSelect('Link','hw-link-'+radio.id,RADIO_KINDS.filter(k=>RADIO_LINKS[k]).map(k=>[k,RADIO_LINKS[k].label]),rk,v=>{if(v===radioCfg.kind||!RADIO_LINKS[v])return;radioCfg.kind=v;save();boardsRadioCfg();if(typeof renderGs==='function')renderGs(true);renderComputers(true);});
    const owner=el('p',{class:'hw-owner',text:'Board: '+radio.name}),esp=!!ESP_PROFILES[radio.kind],bus=hardwareBus(C,radio),lines=el('p',{class:'hint',text:'Settings: '+[...radioSettingLines(radioCfg),...peerSettingLines(radioCfg).after].join(' ')+'. The link\'s own settings, the binding phrase and the other drones (peers: ESP-NOW, the fleet phrase) are on the Ground tab; Install sends them.'});
    if(rk==='ble'){                                                   // Bluetooth LE: the S3's or C3's own radio
      const row=radioWiringRow(radio,bus,esp,r),ok=radio.kind==='s3'||radio.kind==='c3';
      auxiliary.append(hardwareCard(row.device,(second?'Second link':'Radio'),'Bluetooth LE · GATT',owner,hardwareField('Link',pick),
        el('p',{class:ok?'hint':'bad',text:ok?'Built into the ESP32-S3/C3: no wiring. The drone advertises LiftLab\'s service with the binding phrase\'s mark; the command module (an ESP32-S3 or C3, or one on a laptop\'s USB) finds it and connects. Range: tens of metres.':'Bluetooth LE needs an ESP32-S3 or C3: '+radio.name+' can\'t (the ESP32\'s Bluetooth takes memory the flight code needs). Put the Telemetry & radio task on an S3 or C3, or use ESP-NOW.'}),lines));
    }else if(rk==='espnow'||rk==='wifi'){                                   // ESP-NOW, Wi-Fi: the board's own radio, nothing to wire
      const row=radioWiringRow(radio,bus,esp,r);
      auxiliary.append(hardwareCard(row.device,(second?'Second link':'Radio'),rk==='wifi'?'Wi-Fi · UDP':'ESP-NOW · 802.11',owner,hardwareField('Link',pick),
        el('p',{class:rk==='espnow'&&!esp?'bad':'hint',text:rk==='espnow'?(esp?'Built into the ESP32: no wiring. The command module needs an ESP32 too (or an ESP32 on USB as its bridge). Both ends need the same binding phrase.':'ESP-NOW needs an ESP32: '+radio.name+' can\'t do it. Put the Telemetry & radio task on an ESP32, or use Wi-Fi.')
          :'The board\'s own Wi-Fi: no wiring. '+(r.sta?'It joins your network; the command module joins the same one.':'It makes the network (access point, channel '+r.channel+'); the command module joins it.')+' Both ends need the same binding phrase.'}),lines));
    }else if(rk==='nrf24'){                                           // an nRF24L01 module on SPI
      const card=hardwareCard('nRF24L01 module',(second?'Second link':'Radio'),'SPI · '+(r.kbps||1000)+' kbit/s',owner,hardwareField('Link',pick));
      if(esp){const pins=Array.isArray(bus.nrfPins)?bus.nrfPins.slice():[-1,-1,-1,-1,-1];
        ['SCK','MOSI','MISO','CSN','CE'].forEach((n,i)=>card.append(pinPicker(radio,'Module '+n+' GPIO','hw-nrf'+i+'-'+radio.id,pins[i],'nrf'+i,i===2?hardwareInputPins(radio.kind):pinsFor(radio))));
        if(pins.some(p=>p<0))card.append(el('p',{class:'bad',text:'Pick all five pins: the board needs them before it takes radio=nrf24.'}));}
      else card.append(hardwareText('SPI device',bus.nrfSpi||'/dev/spidev0.0',v=>editBoard(radio,{nrfSpi:v},'nrfspi')),hardwareNumber('CE GPIO',bus.nrfCe??25,v=>editBoard(radio,{nrfCe:v},'nrfce'),0,27));
      card.append(el('p',{class:'hint',text:'VCC to 3.3 V, never 5 V, with a 10 µF capacitor (or more) across VCC and GND right at the module: its current comes in bursts, and without one most of these modules drop packets. IRQ isn\'t used. The command module needs one too, on the same data rate and binding phrase; the address and the 8 channels it hops over come from the phrase.'+(esp?'':' On a Pi: SCK pin 23, MOSI 19, MISO 21, CSN pin 24 (CE0, /dev/spidev0.0); SPI on in raspi-config.')}),lines);
      auxiliary.append(card);
    }else{                                                            // ExpressLRS's receiver, or a serial line, on a UART
      const ser=rk==='serial',card=hardwareCard(ser?'Serial line':'ExpressLRS receiver',(second?'Second link':'Radio'),ser?'UART · '+(r.baud||115200)+' baud'+(['',', one way at a time',', up only',', down only'][+r.half]||''):'UART · CRSF',owner,hardwareField('Link',pick));
      if(esp)card.append(pinPicker(radio,ser?'Line output → board RX GPIO':'Receiver TX → board RX GPIO','hw-rx-'+radio.id,bus.crsfRx,'rx',hardwareInputPins(radio.kind)),
        pinPicker(radio,ser?'Line input ← board TX GPIO':'Receiver RX ← board TX GPIO','hw-tx-'+radio.id,bus.crsfTx,'tx',pinsFor(radio)));
      else card.append(hardwareText(ser?'Serial line port':'Receiver serial port',bus.receiverPort||'/dev/ttyUSB1',v=>editBoard(radio,{receiverPort:v},'port')));
      if(ser){
        card.append(el('p',{class:'hint',text:'Whatever carries a UART\'s bytes to the command module: a laser diode or LED on TX and a photodiode on RX (each way), fibre transceivers, an infrared pair, a radio modem in transparent mode (HC-12, SiK, LoRa serial), or a wire. Both ends at the same speed; share GND with the transceivers. Radio modems go one way at a time: set that on the Ground tab.'}),lines);
        if(esp&&(bus.crsfRx<0||bus.crsfTx<0))card.append(el('p',{class:'bad',text:'Pick both pins: the board needs them before it takes radio=serial.'}));
      }else card.append(lines);
      auxiliary.append(card);
    }
  };
  if(radio){
    radioCard(radioCfg,false);
    if(radioTwo())radioCard(radioCfg2,true);
    else auxiliary.append(hardwareCard('Second link','Radio','none',hardwareField('Second link',hardwareSelect('Second link','hw-link2-'+radio.id,[['','None'],...RADIO_KINDS.filter(k=>RADIO_LINKS[k]&&k!==radioCfg.kind).map(k=>[k,RADIO_LINKS[k].label])],'',v=>{if(!v)return;radioCfg2.kind=v;save();boardsRadioCfg2();if(typeof renderGs==='function'){GS_UI.kindShown=null;renderGs(true);}renderComputers(true);})),el('p',{class:'hint',text:'A second link at once: both carry everything; the drone takes the channels from the first while it has them, the second fills in. A laser that goes up only beside a radio, an nRF24L01 beside Bluetooth LE, ExpressLRS beside ESP-NOW.'})));
  }
  for(const card of auxiliary.querySelectorAll('.hw-device'))if(!card.dataset.hwBoard)card.dataset.hwRole='radio';
  renderGroundHardware(group('Command-module wiring','Buttons, sticks and the transmitter on the ground-side board.'),C);
  const advanced=group('Board settings & custom code','Custom sensor driver code lives here. Most devices work with a built-in driver and need no code edits. ESC signal settings are under Motors & servos.');
  for(const b of C.boards){if(!b.tasks.includes('core')||!ESP_PROFILES[b.kind])continue;
    advanced.append(customDriverEditor(C,b));
  }
  const modulePreset=sensors.querySelector('.hw-preset-btn');if(modulePreset&&core)modulePreset.dataset.hwBoard=core.id;
  const report=el('div',{class:'hw-report',role:'status',id:'hardwareReport'}),errors=new Set(),warnings=new Set();
  for(const b of C.boards){const plan=boardWiringPlan(b);plan.errors.forEach(x=>errors.add(x));plan.warnings.forEach(x=>warnings.add(x));}
  groundHardwareErrors(C).forEach(x=>errors.add(x));
  for(const msg of errors)report.append(el('p',{class:'bad',text:msg}));for(const msg of warnings)report.append(el('p',{class:'hint',text:msg}));
  if(!errors.size&&!warnings.size)report.append(el('p',{class:'hint',text:'Wiring checks passed. Install uses these saved connections.'}));
  report.append(el('p',{class:'hint',text:'Flight outputs and I²C sensor drivers run on the flight-core ESP. Distributed outputs, Pi I²C sensor drivers and physical optical-flow drivers remain unsupported.'}));box.append(report);
  if(typeof calRender==='function')calRender();   // (the Calibration section follows the parts)
}
function renderGroundHardware(box,C){
  const g=groundHardware(C);if(!g)return;
  const p=ESP_PROFILES[C.ground.kind];
  const fields=el('div',{class:'hw-fields'});
  for(const [key,values] of Object.entries(g))for(let i=0;i<values.length;i++){
    const title=key==='nrf24'?'nRF24L01 '+['SCK','MOSI','MISO','CSN','CE'][i]:key==='tx'?(i?'Module TX → board RX':'Module RX ← board TX'):({arm:'Arm button',fly:'Fly button',roll:'Roll stick ADC',pitch:'Pitch stick ADC',throttle:'Throttle stick ADC',yaw:'Yaw stick ADC',buzzer:'Buzzer output',led:'LED output'}[key]||key);
    const pins=groundPinList(C,key,i);
    fields.append(pinPicker({...C.ground,id:'ground'},title,'hw-ground-'+key+'-'+i,values[i],key+i,pins,key!=='tx'));
  }
  box.dataset.hwRole='ground';box.querySelector('h3').textContent='Command-module wiring';
  box.append(hardwareDetails('ground',C.ground.name+' · buttons, sticks & transmitter',el('p',{class:'hint',text:'Buttons: GPIO to GND. Sticks: analog ADC. Buzzer/LED: digital output. Transmitter: CRSF UART. Install uses these assignments; arm/fly buttons toggle on each press.'}),fields));
}
function customDriverEditor(C,b){
  const saved=C.wiring?.boards?.[b.id]||{};
  const preset=UI.select({'aria-label':b.name+' C driver preset',id:'hw-preset-'+b.id},...Object.entries(DRIVER_PRESETS).map(([key,p])=>el('option',{value:key,text:p.label})));
  const code=UI.textarea({class:'code',rows:18,spellcheck:'false','aria-label':b.name+' custom sensor C code',id:'hw-code-'+b.id});code.value=HW_UI.drafts.get(b.id)??saved.driverCode??DRIVER_PRESETS['10dof'].code;
  code.addEventListener('input',()=>HW_UI.drafts.set(b.id,code.value));
  const msg=UI.status({class:'hint',role:'status'});
  const load=UI.button({class:'btn',type:'button',text:'Load preset into editor',onclick:()=>{code.value=DRIVER_PRESETS[preset.value].code;HW_UI.drafts.set(b.id,code.value);msg.textContent='Preset loaded. Save it to include it in this design.';}});
  const apply=UI.button({class:'btn',type:'button',text:'Save driver code in design',onclick:()=>{if(code.value.length>65536){msg.textContent='Driver source limit: 64 KB.';return;}HW_UI.drafts.delete(b.id);editWiring(w=>{w.boards[b.id]={...hardwareBus(computers(),b),driverCode:code.value};},'driver'+b.id);}});
  const download=UI.button({class:'btn',type:'button',text:'Export custom_sensors.h',onclick:()=>{const a=el('a',{href:URL.createObjectURL(new Blob([code.value],{type:'text/plain'})),download:'custom_sensors.h'});document.body.append(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),1000);msg.textContent='Exported source. Rebuild firmware, install the custom .bin files, then send this design’s settings.';}});
  const d=hardwareDetails('driver'+b.id,b.name+' · custom sensor drivers (C)',el('p',{class:'hint',text:'Built-in drivers need no compilation. Custom C uses the same I²C pins shown on the device cards. Select Custom C driver on those cards to enable these callbacks.'}),hardwareField('Start from a preset',preset),load,code,el('div',{class:'hw-fields'},apply,download),msg,
    hardwareDetails('build'+b.id,'Build & install instructions',el('p',{class:'hint',text:'Browser compilation is possible, but LiftLab does not yet bundle a C compiler or emulate sensor registers. Export source and compile for your ESP chip with ESP-IDF. The simulator currently uses the sensor models in Airframe.'}),el('pre',{class:'inst-code',text:'cp /path/to/custom_sensors.h runner/fc/esp32/main/custom_sensors.h\nsh tools/build_firmware.sh\n# Install → Use firmware files from this computer\n# Select firmware/'+ESP_PROFILES[b.kind].chip+'-flight/*.bin'}),el('p',{class:'hint',text:'init: 0 success. IMU read: 0 success, gyro rad/s, acceleration m/s². Barometer/compass read: 1 new sample, 0 waiting, metres / µT. custom_read/custom_write access I²C registers. Keep reads nonblocking; native driver code affects flight timing.'})));
  d.id='hw-editor-'+b.id;return d;
}

// All diagrams reuse the same allowed pins and design edits as the Parts fields.
// Shared buses have one entry per board, even when several cards expose them.
const gpioFields=new Map();
function pinPicker(b,label,id,value,key,pins,optional=true){
  const field={board:b.id,label,key,value,pins,optional};
  gpioFields.set(b.id+'/'+key,field);
  const name=value<0?'Not connected':'GPIO '+value;
  const pad=modelPins(boardModel(computers(),b)).find(p=>p.gpio===value);
  const display=name+(pad?.num?' · pin '+pad.num:pad&&pad.label!==String(value)?' · '+pad.label:'');
  return hardwareField(label,el('button',{class:'btn gpio-edit',type:'button',id,value,'aria-haspopup':'dialog',
    'aria-label':'Edit '+label+' · '+display,onclick:()=>openGpioPicker(field)},
    el('span',{text:display}),el('span',{text:'Edit'})));
}

function gpioBoard(C,id){
  return id==='ground'?{...C.ground,id}:C.boards.find(x=>x.id===id);
}
// Apply all assignments to one design copy, including swaps through a spare pin.
function applyPinChanges(C,changes){
  const w=C.wiring??={};w.parts??={};w.boards??={};
  for(const {field:f,value:n} of changes.values()){
    if(f.ground){f.apply(w,n);continue;}
    const k=f.key;
    if(f.board==='ground'){
      C.ground.wiring??=structuredClone(groundHardware(C));
      C.ground.wiring[k.slice(0,-1)][Number(k.slice(-1))]=n;
      continue;
    }
    const part=/^(part|imupow)(\d+)$/.exec(k);
    if(part){(w.parts[part[2]]??={})[part[1]==='part'?'pin':'powerPin']=n;continue;}
    const bus=w.boards[f.board]??={};
    if(/^nrf\d$/.test(k))(bus.nrfPins??=Array(5).fill(-1))[Number(k.slice(-1))]=n;
    else bus[({battery:'batteryPin',battery2:'batteryPin2',rx:'crsfRx',tx:'crsfTx'})[k]||k]=n;
  }
}
function projectedClaims(C,b,edit){
  return b.id==='ground'?[...gpioFields.values()].filter(f=>f.board==='ground')
    .map(f=>({key:f.key,name:f.label,pin:edit?edit.get(f):f.value})).filter(c=>c.pin>=0):hardwarePinClaims(C,cfg.comps,b);
}
function gpioMap(b,field,value=field?.value,edit){
  const C=edit?.design||computers(),board=gpioBoard(C,b.id);
  if(!board)return new Map();
  const claims=projectedClaims(C,board,edit);
  const uses=b.id==='ground'?new Map():boardPinUses(C,cfg.comps,board);
  const result=new Map();
  for(const n of new Set([...modelPins(boardModel(C,board)).map(p=>p.gpio),...(field?.pins||[])])){
    if(n==null)continue;
    const owners=claims.filter(x=>x.pin===n), names=uses.get(n)?.map(x=>x.text)||owners.map(x=>x.name);
    const fields=owners.map(x=>gpioFields.get(b.id+'/'+x.key)).filter(Boolean);
    const state=value===n?'current':names.length?'taken':field?.pins.includes(n)?'available':'unavailable';
    result.set(n,{state,fields,title:['GPIO '+n,...names,field?state:fields.length?'Edit connection':''].filter(Boolean).join(' · ')});
  }
  return result;
}
function bindGpioDiagram(box,b,edit,index,start,visiblePins,afterMove,preview=edit){
  const pins=gpioMap(b,edit?.field,edit?.value,preview);
  box.querySelector('svg')?.setAttribute('role','group');
  for(const g of box.querySelectorAll(index==null?'[data-gpio]':'[data-board-index="'+index+'"]')){
    g.querySelector('circle,rect.pd-pin')?.classList.add('gpio-pad');
    const n=Number(g.dataset.gpio), info=pins.get(n);
    if(!info)continue;
    const {state,fields,title}=info;
    if(edit)g.dataset.state=state;
    const tip=document.createElementNS(g.namespaceURI,'title');
    tip.textContent=title;g.prepend(tip);
    const switchWire=fields.length&&state==='taken'&&(start?visiblePins.has(n):edit?.switchField);
    const enabled=edit?state==='available'||switchWire:fields.length>0&&(!visiblePins||visiblePins.has(n));
    if(!enabled)continue;
    const choose=()=>{
      if(edit&&!switchWire)return edit.move(n);
      if(edit?.switchField)return edit.switchField(fields[0]);
      if(start&&fields.length===1)return start(fields[0]);
      openGpioPicker(fields[0],fields,afterMove);
    };
    g.setAttribute('role','button');g.setAttribute('tabindex','0');g.setAttribute('aria-label',title);
    g.addEventListener('click',e=>{e.stopPropagation();choose();});
    g.addEventListener('keydown',e=>{if(['Enter',' '].includes(e.key)){e.preventDefault();e.stopPropagation();choose();}});
  }
}
const gpioName=n=>n<0?'Disconnected':'GPIO '+n;
function gpioGuide(field,value,C=computers()){
  const b=gpioBoard(C,field.board),model=boardModel(C,b);
  const shared=['sda','scl'].includes(field.key),changed=value!==field.value;
  const devices=shared?cfg.comps.filter(c=>c.type==='sensor'&&I2C_SENSOR_KINDS.includes(c.kind)&&hardwareOwner(C,c)===b).map(c=>c.name):[];
  if(shared&&b.tasks.includes('core')){
    const monitor=powerMonitor(C,cfg.comps);
    if(monitor)devices.push(monitor.def.label);
  }
  const signal=shared?'I²C '+field.key.toUpperCase()+(devices.length===1?' · '+devices[0]:''):field.label.replace(/ GPIO$/,'');
  const pin=n=>{
    const pad=modelPins(model).find(p=>p.gpio===n);
    return el('span',{class:'gpio-number'},gpioName(n),pad?.num?el('small',{text:'Pin '+pad.num}):null);
  };
  const other=field.key==='sda'?'scl':'sda';
  const impact=devices.length>1?devices.join(', ')+' share '+field.key.toUpperCase()+' on '+b.name+'. Moving it updates all '+devices.length+' devices. '+other.toUpperCase()+' uses '+gpioName(hardwareBus(C,b)[other])+'.':'';
  return el('div',{class:'gpio-guide'},
    el('div',{class:'gpio-summary'},el('strong',{text:signal}),
      el('div',{class:'gpio-route'},pin(field.value),changed?'→':null,changed?pin(value):null,
        changed?el('small',{class:'gpio-unsaved',text:'Unsaved'}):null)),
    impact?el('p',{class:'gpio-impact',text:impact}):null,
    el('div',{class:'gpio-key'},...['Current','Available','Taken','Unavailable'].map(text=>el('span',{'data-state':text.toLowerCase(),text:text==='Current'&&changed?'Preview':text}))),
    el('output',{class:'gpio-status',role:'alert'}));
}

// Only Save calls the existing design mutation. Previews never touch the simulator,
// the undo stack or the saved wiring. Both dialogs guard every way out of a draft.
function gpioDraft(dialog,redraw,onSave){
  let field=null,design=computers();
  const changes=new Map(),original=JSON.stringify(design);
  const id=f=>f.ground?f:f.board+'/'+f.key;
  const get=f=>f?(changes.get(id(f))?.value??f.value):undefined;
  const save=el('button',{type:'button',class:'btn gpio-save',text:'Save',onclick:()=>commit(false)});
  const close=el('button',{type:'button',class:'btn',text:'Close',onclick:leave});
  const count=el('small',{'aria-live':'polite',class:'gpio-count'});
  const actions=el('div',{class:'gpio-actions'},count,save,close);
  function sync(){
    save.disabled=!changes.size;save.hidden=!field&&!changes.size;
    count.textContent=changes.size?changes.size+' pending':'';
  }
  function begin(f){field=f;sync();}
  function move(n){
    if(n===field.value)changes.delete(id(field));else changes.set(id(field),{field,value:n});
    design=structuredClone(computers());applyPinChanges(design,changes);
    sync();redraw();
  }
  function commit(closing){
    if(JSON.stringify(computers())!==original){
      count.textContent='Design changed. Reopen wiring to review.';return;
    }
    dialog.close();
    if([...changes.values()].some(c=>c.field.board==='ground'))setComputers(design,'ground-wiring');
    else editWiring(w=>Object.assign(w,design.wiring),'pin-batch-'+performance.now());
    if(!closing)onSave?.(field,get(field));
  }
  function leave(){
    if(!changes.size)return dialog.close();
    const prompt=el('dialog',{class:'gpio-confirm','aria-label':'Unsaved wiring changes'},
      el('strong',{text:'Save wiring changes?'}),
      ...[...changes.values()].map(({field:f,value:n})=>el('p',{text:f.ground?'Ground pads · '+f.label:f.label+' · '+gpioName(f.value)+' → '+gpioName(n)})));
    const action=(text,fn,cls='')=>el('button',{type:'button',class:'btn '+cls,text,onclick:()=>{prompt.close();fn();}});
    prompt.append(el('div',{class:'gpio-actions'},action('Keep editing',()=>{}),action('Discard',()=>dialog.close()),action('Save',()=>commit(true),'gpio-save')));
    prompt.addEventListener('close',()=>prompt.remove(),{once:true});
    document.body.append(prompt);prompt.showModal();
  }
  dialog.addEventListener('cancel',e=>{e.preventDefault();close.click();});
  dialog.addEventListener('click',e=>{
    if(e.target!==dialog)return;
    const r=dialog.getBoundingClientRect();
    if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)close.click();
  });
  sync();
  return {actions,begin,move,get,get design(){return design;},get field(){return field;},get value(){return get(field);}};
}
// Fit labels to the rendered face, keeping the full endpoint in the tooltip.
function fitGpioLabels(scroll){
  for(const tag of scroll.querySelectorAll('.pd-tag')){
    const text=tag.querySelector('text'),rect=tag.querySelector('rect');
    const full=tag.querySelector('title').textContent;
    text.textContent=full;
    const limit=PD.labelW-20;
    if(text.getComputedTextLength()>limit){
      let lo=0,hi=full.length;
      while(lo+1<hi){
        const mid=(lo+hi)>>1;
        text.textContent=full.slice(0,mid)+'…';
        if(text.getComputedTextLength()<=limit)lo=mid;else hi=mid;
      }
      text.textContent=full.slice(0,lo).trimEnd()+'…';
    }
    const bounds=text.getBBox();
    rect.setAttribute('x',bounds.x-7);
    rect.setAttribute('width',bounds.width+14);
  }
}
function openGpioPicker(field,fields=[field],afterMove){
  const C=computers(),b=gpioBoard(C,field.board);
  if(!b)return;
  const dialog=el('dialog',{class:'trace-dialog gpio-picker','aria-label':'Edit wiring'});
  const draft=gpioDraft(dialog,draw,afterMove),body=el('section',{});
  draft.switchField=f=>{draft.begin(f);draw();};
  const model=boardModel(C,b),shown=new Set(modelPins(model).map(p=>p.gpio));
  dialog.append(el('header',{},el('strong',{text:'Edit wiring'}),draft.actions),body);
  function draw(){
    const {field,value,move}=draft;
    const previous=body.querySelector('.pd-scroll');
    const left=previous?.scrollLeft,y=previous?.getBoundingClientRect().top;
    body.replaceChildren();
    if(fields.length>1)body.append(el('div',{},'Choose the connection to move. ',
      ...fields.map(f=>el('button',{class:'btn sm',type:'button',text:f.label,'aria-pressed':String(field===f),
        onclick:()=>{if(f!==field)draft.switchField(f);}}))));
    body.append(gpioGuide(field,value,draft.design));
    if(model){
      const D=draft.design,board=gpioBoard(D,b.id),uses=b.id==='ground'?new Map():boardPinUses(D,cfg.comps,board);
      if(b.id==='ground')for(const {pin,name} of projectedClaims(D,board,draft))uses.set(pin,[...(uses.get(pin)||[]),{kind:'signal',text:name}]);
      body.append(boardPinoutView(D,board,{uses,edit:draft}),
        el('details',{class:'gpio-orientation'},el('summary',{text:'Board orientation and power pins'}),
          el('p',{text:model.hold||model.top}),
          el('p',{text:'Select a ground wire in Board view to choose its physical pads. Moving a signal leaves power and ground unchanged.'})));
    }
    const extra=field.pins.filter(n=>!shown.has(n));
    if(extra.length){
      const map=gpioMap(b,field,value,draft),list=el('details',{open:model&&!extra.includes(value)?null:''},el('summary',{text:model?'Other chip GPIOs outside this pinout':b.name+' GPIOs'}));
      for(const n of extra){
        const {state,title}=map.get(n);
        list.append(el('button',{type:'button',class:'btn sm',title,text:gpioName(n),'aria-pressed':String(n===value),disabled:state==='available'?null:'',onclick:()=>move(n)}));
      }
      body.append(list);
    }
    if(field.optional&&value>=0&&!['sda','scl'].includes(field.key))body.append(el('button',{class:'btn sm',type:'button',text:'Disconnect',onclick:()=>move(-1)}));
    const scroll=body.querySelector('.pd-scroll'),active=scroll?.querySelector('[data-state=current]');
    if(scroll){
      fitGpioLabels(scroll);
      scroll.scrollLeft=left??(scroll.scrollWidth-scroll.clientWidth)/2;
      if(previous)dialog.scrollTop+=scroll.getBoundingClientRect().top-y;
    }
    if(active){
      active.setAttribute('tabindex','-1');
      active.focus({preventScroll:true});
      if(!previous)active.scrollIntoView({block:'nearest',inline:'nearest'});
    }
  }
  dialog.addEventListener('close',()=>dialog.remove(),{once:true});
  draft.begin(field);document.body.append(dialog);dialog.showModal();draw();
}
