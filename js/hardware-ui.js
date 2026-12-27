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
// A setting of a type (one of its fields): a number to type, a switch or a choice
function hardwareTypeField(name,id,f,v,set){
  if(f.check){const i=UI.input({type:'checkbox',id});i.checked=!!v;i.addEventListener('change',()=>set(i.checked));return el('label',{class:'check',for:id},i,f.check);}
  if(f.choices)return hardwareField(f.label,hardwareSelect(name+' '+f.label,id,f.choices,v,set));
  const k=f.k||1,lo=f.hmin??f.min,hi=f.hmax??f.max,at=x=>+(x*k).toFixed(6);
  return hardwareNumber(f.label+(f.u?' ('+f.u+')':''),at(v),x=>{x/=k;if(x>=lo&&x<=hi&&(!f.int||Number.isInteger(x)))set(x);},at(lo),at(hi));
}
const more=n=>{n.classList.add('more-f');return n;};   // (Detailed settings: ui-components.js MORE)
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
  const volts=(ESC_CELL.flat*bus.escCellsMin).toFixed(1)+'–'+(ESC_CELL.full*bus.escCellsMax).toFixed(1)+' V',batt=typeof battCfg==='function'?escCells(powerSpec(battType(),battCfg())):null;
  const card=UI.card({class:'hw-device hw-esc'},el('div',{class:'hw-device-title'},el('b',{text:'ESC configuration'}),el('span',{class:'hw-kind',text:b.name})),
    el('p',{class:'hint',text:'Every motor on '+b.name+' with the PWM ESC driver gets this signal: one timer drives them all.'}),type,
    el('div',{class:'hw-fields'},num('escHz','signal frequency (Hz)',50,490),num('escStop','stop pulse (µs, 0: none)',0,2000),num('escMin','start pulse at zero throttle (µs)',800,2200),num('escMax','full-throttle pulse (µs)',800,2200),
      num('escCellsMin','fewest cells (S)',1,14),num('escCellsMax','most cells (S)',1,14)),
    el('p',{class:'hint',text:'Period '+(1e6/bus.escHz).toFixed(0)+' µs. '+(bus.escStop>0?'Stopped: '+bus.escStop+' µs ('+duty(bus.escStop)+' duty). ':'Stopped: the start pulse. ')+'Throttle 0→100%: '+bus.escMin+'→'+bus.escMax+' µs ('+duty(bus.escMin)+'→'+duty(bus.escMax)+'). Pulses longer than the period minus 100 µs are refused.'}),
    el('p',{class:'hint',text:'Power: '+cells+' ('+volts+')'+(batt?' · the battery is '+batt+'S'+(batt<bus.escCellsMin||batt>bus.escCellsMax?', outside this range':''):'')+'. The signal is 3.3 V logic; check the ESC accepts it, and share ground.'}));
  if(P&&P.note)card.append(el('p',{class:'hint',text:P.note}));
  card.dataset.hwBoard=b.id;return card;
}
// Another motor on a part (its type's id), from its wiring or from its own card: one undo step
function motorSwap(c,id){if(id===motorTypeId(c))return;editWiring(w=>motorUse(c,id,w.parts,cfg.comps),'motor'+c.id);structural();}
// A motor's card: what drives it, then its pins, its encoder's, or its bus. A pin left alone is picked for it
// (motor-wiring.js), so none of these can be disconnected but a propeller motor's and a servo's.
function motorWireCard(C,c,owner,board,{update,editBoard,pins}){
  const T=motorTypeOf(c),p=partWiring(c),saved=C.wiring?.parts?.[c.id]||{},joint=c.type==='joint',chip=motorChip(c,T,C),B=MOTOR_BUS_PINS[T.signal],bus=owner&&hardwareBus(C,owner),esp=owner&&ESP_PROFILES[owner.kind];
  const duty=['pwm','bridge'].includes(T.signal),hz=owner?boardPwmHz(C,cfg.comps,owner):0,stage=chip?chipName(chip):'MOSFET',first=s=>s[0].toUpperCase()+s.slice(1);
  const card=hardwareCard(c.name,joint?first(T.short||T.word||'motor'):'Motor',B?B.name+' · ID '+motorSetting(c,'busId',T,C):duty?stage+(hz?' · '+hz+' Hz PWM':''):joint?'PWM servo · 50 Hz':'PWM ESC signal',board);
  const pick=(...a)=>pinPicker(owner,...a),tip=text=>more(el('p',{class:'hint',text}));
  if(!joint)card.append(hardwareField('Motor driver',hardwareSelect(c.name+' motor driver','hw-motor-driver-'+c.id,motorChoices(c),motorTypeId(c),v=>motorSwap(c,v))));
  else if(T.drivers)card.append(hardwareField('Driver chip',hardwareSelect(c.name+' driver chip','hw-chip-'+c.id,Object.entries(T.drivers).map(([k,d])=>[k,d.label]),motorChipId(c,T,C),v=>update({driver:v}))));
  if(owner&&!joint)card.append(pick(c.name+(duty?' gate GPIO':' signal GPIO'),'hw-pin-'+c.id,p.pin,'part'+c.id,pins));
  if(owner&&joint){   // (a bridge's inputs in a row, an encoder's two in another)
    const all=motorPins(c,C),f=q=>pick(c.name+' '+(q.line||'signal')+' GPIO','hw-pin-'+c.id+(q.key==='pin'?'':'-'+q.key),p[q.key]??-1,jointKey(c.id,q.key),q.role==='in'?hardwareInputPins(owner.kind):pins,!q.line);
    for(const L of [all.filter(q=>q.role!=='in'),all.filter(q=>q.role==='in')])if(L.length)card.append(L.length>1?el('div',{class:'hw-fields'},...L.map(f)):f(L[0]));
  }
  if(owner&&B&&esp){   // a bus: its pins and speed are its board's, the same on every card
    const id=(T.fields||[]).find(f=>f.path&&f.path[0]==='busId')||{},W=jointWiring(C,cfg.comps,owner),list=busJoints(C,cfg.comps,owner,T.signal),others=list.filter(x=>x!==c).map(x=>x.name),rate=motorBaud(owner,T.signal,list,C),serial=T.signal==='serial';
    card.append(hardwareNumber('ID',motorSetting(c,'busId',T,C),v=>{if(!Number.isInteger(v)||v<(id.min??0)||v>(id.max??253))return renderComputers(true);c.busId=v;edited(c,'busId');renderComputers(true);},id.min??0,id.max??253),
      el('div',{class:'hw-fields'},...B.pins.map(([key,line,role])=>pick(B.name+' '+line+' GPIO','hw-'+key+'-'+c.id,W.bus[key]??-1,key,role==='in'?hardwareInputPins(owner.kind):pins,false))));
    if(others.length)card.append(el('p',{class:'hint',text:'Shared with '+others.join(', ')+'.'}));
    if(serial){const f=pick(B.name+' direction GPIO','hw-servoDir-'+c.id,W.bus.servoDir??-1,'servoDir',pins);card.append(W.bus.servoDir>=0?f:more(f));}
    card.append(more(serial?hardwareNumber('Speed (bit/s)',rate,v=>editBoard(owner,{servoBaud:v},'servoBaud'),9600,4000000)
      :hardwareField('Speed',hardwareSelect(B.name+' speed','hw-canBaud-'+c.id,CAN_BAUDS.map(v=>[v,baudName(v)]),rate,v=>editBoard(owner,{canBaud:Number(v)},'canBaud')))),
      tip(serial?'TX and RX go to a bus servo adapter, one wire from there to every servo. An adapter that has to be told when it sends gets the direction pin. Share GND.'
        :'TX and RX go to a 3.3 V CAN transceiver; CANH and CANL from there to every motor, with 120 Ω between them at both ends. Share GND.'));
  }
  if(duty&&bus)card.append(...[hardwareNumber(c.name+' PWM frequency (Hz)',bus.brushedHz,v=>editBoard(owner,{brushedHz:v},'brushedHz'),1000,30000),
    hz<bus.brushedHz?el('p',{class:'hint',text:'It runs at '+hz+' Hz: a driver chip here switches no faster.'}):null,
    joint?null:hardwareNumber(c.name+' maximum duty (%)',p.maxDuty??100,v=>update({maxDuty:v}),1,100),
    el('p',{class:'hint',text:joint&&chip&&chip.inputs!=='pwm'?'One frequency for every MOSFET and bridge on this board. A 10 kΩ pulldown on each input keeps the motor still while the board starts. Share GND.'
      :'One frequency for every MOSFET and bridge on this board. High is on, one way; zero when stopped. Use a gate pulldown and a flyback diode. Share GND.'})].filter(Boolean).map(more));
  if(joint&&p.encA!=null)card.append(tip('The encoder’s two signals, 3.3 V. If the angle runs the wrong way, swap A and B.'));
  if(!joint&&!duty&&bus){const k=escPresetOf(bus);card.append(tip((k==='custom'?'Custom ESC':ESC_PRESETS[k].label.split(' · ')[0])+' · '+escSummary(bus)+' · set in '+owner.name+' · ESC configuration'));}
  if(joint&&'center' in T.params)card.append(hardwareDetails('servo'+c.id,'Pulse calibration',hardwareNumber(c.name+' centre µs',saved.center??1500,v=>update({center:v}),800,2200),
    'usPerRad' in T.params?hardwareNumber(c.name+' µs/radian',saved.usPerRad??(500/(Math.PI/4)),v=>update({usPerRad:v}),-2000,2000):null));
  card.dataset.hwPart=c.id;return card;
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
  const pinsFor=b=>ESP_PROFILES[b.kind]?ESP_PROFILES[b.kind].pins:boardGpio(b.kind);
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
  const outputs=group('Motors & servos','Where each one is wired: its board, its driver, its pins.');
  const sensors=group('Sensors','Choose a device driver, then wire the pins shown. I²C sensors on one board share SDA and SCL; each needs its own address.');
  const core=C.boards.find(b=>b.tasks.includes('core'));
  if(core&&ESP_PROFILES[core.kind]&&parts.some(c=>c.type==='motor'&&partWiring(c).driver==='pwm'))outputs.append(escConfigCard(C,core,editBoard));
  for(const c of parts){
    const p=partWiring(c),owner=hardwareOwner(C,c),saved=C.wiring?.parts?.[c.id]||{};
    const update=patch=>editWiring(w=>{w.parts[c.id]={...w.parts[c.id],...patch};},c.id);
    const task=TASKS[c.type==='sensor'&&(sensorTypeOf(c)||{}).board||'core'].short;
    const automatic=!Object.hasOwn(saved,'board');
    const tof=c.type==='sensor'&&c.kind==='tof',boards=partBoards(C,c);
    const board=hardwareField('Board',hardwareSelect(c.name+' board','hw-board-'+c.id,[['auto','Automatic: with '+task],['off','No board (off)'],...boards.map(b=>[b.id,b.name])],automatic?'auto':(saved.board??'off'),v=>partToBoard(c,v)));
    if(automatic)board.append(el('span',{class:'hint',text:(owner?'Now on '+owner.name+'.':'No board does '+task+'.')+' It follows that job when you move it (Architecture).'}));
    if(c.type==='motor'||c.type==='joint'){outputs.append(motorWireCard(C,c,owner,board,{update,editBoard,pins:owner?pinsFor(owner):[]}));continue;}
    if(c.type==='latch'){
      const card=hardwareCard(c.name,'Latch','Simulator only',el('p',{class:'hint',text:'The simulator opens and closes it. On the real drone nothing drives a latch yet.'}));card.dataset.hwPart=c.id;outputs.append(card);continue;
    }
    const defs=sensorDrivers(c),def=defs[p.driver]||{addresses:[]},i2c=sensorOnI2c(c),custom=p.driver==='custom',U=owner&&(boardLinux(owner.kind)||{}).uart;
    const card=hardwareCard(c.name,(sensorTypeOf(c)||{}).label||c.kind,i2c?'I²C · SDA + SCL':c.kind==='fix'?(U&&p.port===U.port?'UART NMEA · Pi GPIO '+U.tx+'/'+U.rx:'Serial NMEA · USB adapter'):c.kind==='flow'&&p.driver==='picam'?'Pi camera (CSI) · dfb_flow':'Simulation only',board,
      hardwareField('Device / driver',hardwareSelect(c.name+' device','hw-driver-'+c.id,Object.entries(defs).map(([k,d])=>[k,d.label]),p.driver,v=>sensorUseDriver(c,v))));
    if(i2c&&owner){
      card.append(sensorBusFields(owner,c),more(el('p',{class:'hint',text:'Shared with all I²C sensors on '+owner.name+'. Changing either pin updates the whole bus.'})));
      if(def.addresses.length)card.append(hardwareField('I²C address',hardwareSelect(c.name+' I2C address','hw-address-'+c.id,def.addresses.map(a=>[a,a?'0x'+a.toString(16):'Auto address']),p.address,v=>update({address:Number(v)}))));
      if(tof&&boardLinux(owner.kind))card.append(more(el('p',{class:'hint',text:owner.tasks.includes('nav')?'The Pi\'s software reads it, 10 times a second: the height above the ground for the navigation, beside the optical-flow camera when there is one (mount it alongside, looking down). The barometer\'s offset is learned from it; above its 2.5 m reach the barometer carries on.':'Pi software reads the rangefinder over I²C. Put it on the Pi with the navigation for the flight estimator to use it.'})));
      card.append(more(el('p',{class:'hint',text:c.kind==='tof'?'Connect GND and power. Use a bidirectional level shifter if the sensor side uses 5 V I²C pull-ups.':'Connect sensor GND to board GND. Use the module’s specified supply and 3.3 V logic.'})));
    }
    if(owner){const own=sensorOwnPins(c);   // its own GPIO lines (an interrupt, a shutdown line, an analog output), from its type
      for(const P of own){const g=(p.pins||{})[P.name]??-1,f=pinPicker(owner,c.name+' '+P.name+(P.optional?'':' (needed)'),'hw-spin-'+c.id+'-'+P.name,g,'spin'+c.id+'.'+P.name,sensorPinChoices(owner,P.role));card.append(P.optional&&g<0?more(f):f);}   // (an optional pin not wired: under Detailed settings)
      if(own.length)card.append(more(el('p',{class:'hint',text:own.map(P=>P.name+': '+PIN_ROLES[P.role]).join(' · ')+'. LiftLab draws and checks these; the firmware reads them once the sensor has a driver of its own.'})));
    }
    if(c.kind==='fix')card.append(hardwareText(c.name+' serial port',saved.port||'/dev/ttyUSB0',v=>update({port:v})),el('p',{class:'hint',text:saved.port==='/dev/serial0'?'GPS TX → Pi GPIO 15 (RX), GPS RX ← GPIO 14 (TX), share GND. The flight link must use another port.':'GPS TX → USB adapter RX; GPS RX ← adapter TX (if needed); share GND. A USB adapter uses no Pi GPIO. Use /dev/serial0 for the fixed GPIO 14/15 UART.'}));
    if(c.kind==='flow'&&p.driver!=='picam')card.append(more(el('p',{class:'hint',text:'Simulated only. A Raspberry Pi camera looking down (CSI) is the real one: choose Pi camera.'})));
    if(c.kind==='flow'&&p.driver==='picam')card.append(more(hardwareDetails('flowcam'+c.id,'Camera and lens',
      hardwareNumber(c.name+' radians per pixel',saved.radPx??0.004,v=>update({radPx:v,...FLOW_UNMEASURED}),0.0002,0.05),
      hardwareField('Picture mirrored',hardwareSelect(c.name+' mirrored','hw-mirror-'+c.id,[['0','No'],['1','Yes (left–right)']],String(saved.mirror?1:0),v=>update({mirror:v==='1',...FLOW_UNMEASURED}))),
      hardwareNumber(c.name+' frames a second',saved.fps??30,v=>update({fps:v}),5,90),
      el('p',{class:'hint',text:'The Pi\'s software takes one reading from each camera frame. Calibration measures how it is turned and puts its readings right, so these can stay as they are; changing one means measuring again. A downward rangefinder (TOF250) on this Pi gives the height.'}))));
    if(c.kind==='flow'&&def.id>0)card.append(UI.button({class:'btn sm',type:'button',text:'Measure it: Calibration',title:'Tuning → Calibration: how the sensor is turned, whether it reads mirrored or to another scale',onclick:()=>calOpen('flowCalFold')}));
    if(c.kind==='imu'&&owner&&ESP_PROFILES[owner.kind]){
      const lv=saved.level==null||saved.level==='boot'?'boot':saved.level==='off'?'off':'trim';
      const box=hardwareDetails('level'+c.id,'Level',hardwareField('Which way is level',hardwareSelect(c.name+' level','hw-level-'+c.id,[['boot','As it sits at power-up (keep it level and still then)'],['off','The mount as set in Airframe'],['trim','A fixed trim (to start on a slope)']],lv,v=>update({level:v==='trim'?(lv==='trim'?saved.level:'0,0'):v}))));
      if(lv==='trim')box.append(hardwareText('Level trim: roll,pitch (°)',saved.level,v=>update({level:v})));
      box.append(el('p',{class:'hint',text:lv==='boot'?'At power-up the flight controller measures the gyro’s offset and takes the way it sits as level: a sensor fitted tilted, even on its edge, is trimmed out. Start it on a level surface.':lv==='off'?'Level is what the IMU mount in Airframe says; a sensor fitted tilted shows as a tilt.':'What a level drone reads, in degrees: the flight controller reports it after `level` (the drone card’s Level here, the Pi panel’s L key), to keep for a start on a slope.'}));
      box.append(hardwareNumber('Board turned about straight up (°)',saved.levelYaw??0,v=>update({levelYaw:v}),-180,180),el('p',{class:'hint',text:'Gravity says which way is up, not which way the board faces: tilt the drone by hand with LiftLab connected: the 3D view should tilt the same way. If roll and pitch swap, set 90 or −90 here (level_yaw=); if both turn the wrong way, 180. 0: as the airframe’s IMU mount says.'}));
      card.append(more(box));
      // the IMU's calibration (acc_bias=, acc_scale=, gyro_bias=): Tuning → Calibration measures it
      const k=saved.cal, ok=sensorCalOk(k), f3=(a,m,d)=>a.map(x=>(x*m).toFixed(d)).join(', ');
      const cbox=hardwareDetails('imucal'+c.id,'Calibration'+(ok?' · measured':''),el('p',{class:'hint',text:ok?`Measured ${k.at?new Date(k.at).toLocaleString():''}${k.fitted?'':' (one gain for all three axes)'}. Offsets ${f3(k.accBias,1000/G,0)} mg, gains ${f3(k.accScale,1,4)}, gyro offset ${f3(k.gyroBias,R2D,2)} °/s, in the board’s own axes.`:'Not calibrated: at power-up the flight controller measures the gyro’s offset and a gain that makes the accelerometer read 1 g lying still. Calibration (in this tab) measures the offsets and gains, and which way the board sits.'}));
      if(saved.cal)cbox.append(UI.button({class:'btn sm',type:'button',text:'Clear calibration',title:'Forget the measured offsets and gains (the mount in Airframe stays)',onclick:()=>update({cal:undefined})}));
      card.append(cbox);
      card.append(UI.button({class:'btn sm',type:'button',text:'Measure it: Calibration',title:'Tuning → Calibration: which way the board sits, its offsets and gains',onclick:()=>calOpen('sensorCalFold')}));
      // the IMU's supply on a GPIO (imu_power=): a chip latched up by a spike answers nothing until its power goes
      const pw=Number.isInteger(saved.powerPin)?saved.powerPin:-1;
      const pbox=hardwareDetails('imupow'+c.id,'Power switch',pinPicker(owner,c.name+' power GPIO','hw-imupow-'+c.id,pw,'imupow'+c.id,pinsFor(owner)));
      if(pw>=0)pbox.append(hardwareField('What the pin drives',hardwareSelect(c.name+' power switch','hw-imupowlvl-'+c.id,[[1,'The module’s VCC, straight from the pin (on while high)'],[0,'A P-MOSFET’s gate (on while low)']],saved.powerLevel===0?0:1,v=>update({powerLevel:Number(v)}))));
      pbox.append(el('p',{class:'hint',text:'Optional. An IMU knocked out by a voltage spike (motors starting) can stop answering until its power is taken away. With its power on a GPIO, the flight controller switches it off and on when nothing else brings it back, and at every start. A GY-521/GY-87 draws a few mA: its VCC can come straight from the pin. Sensors sharing the module’s supply restart with it.'}));
      card.append(more(pbox));
    }
    if(c.kind==='mag'&&p.driver!=='none')card.append(UI.button({class:'btn sm',type:'button',text:'Measure it: Calibration',title:'Tuning → Calibration: what the drone adds to the compass, how it sits, its gains',onclick:()=>calOpen('compassCalFold')}));
    if(c.kind==='mag'&&p.driver!=='none')card.append(hardwareDetails('mag'+c.id,'Compass calibration',hardwareText('Compass offsets (µT)',saved.bias||'0,0,0',v=>update({bias:v})),hardwareText('Compass scale XYZ',saved.scale||'1,1,1',v=>update({scale:v})),el('p',{class:'hint',text:'Three comma-separated values, X,Y,Z; Calibration measures them. Set orientation in Airframe.'})));
    if(custom&&owner)card.append(UI.button({class:'btn',type:'button',text:'Edit C driver for '+owner.name,onclick:()=>{openComputerView({kind:'board',id:owner.id});const d=$('#hw-editor-'+owner.id);if(d){d.open=true;HW_UI.open.add('driver'+owner.id);$('#hw-code-'+owner.id).focus();}}}));
    card.dataset.hwPart=c.id;sensors.append(card);
  }
  const auxiliary=group('Power & radio','These connections belong to the board that does that job. Settings are included when installing the design.');
  if(core&&ESP_PROFILES[core.kind]){
    const bus=hardwareBus(C,core),battery=motorPack(C,cfg.comps)||cfg.comps.find(c=>c.battery);
    // how an analog pin reads a pack: its type (power-models.js, a monitor on an analog pin)
    const adcAs=(key,id)=>{const L=Object.values(TYPES.power).filter(t=>t.kind==='monitor'&&t.bus==='adc'),now=L.some(t=>t.id===bus[key])?bus[key]:'divider';
      return [L.length>1?hardwareField('Type',hardwareSelect('Voltage sensor type','hw-'+id+'-as-'+core.id,L.map(t=>[t.id,t.label]),now,v=>editBoard(core,{[key]:v},key))):null,typeEditBtn('power',now,t=>editBoard(core,{[key]:t.id},key),'hw-'+id+'-type-'+core.id)].filter(Boolean);};
    auxiliary.append(hardwareBoardCard(core,battery?.name?battery.name+' voltage':'Battery voltage','Voltage sensor','Analog ADC · resistor divider',el('p',{class:'hw-owner',text:'Board: '+core.name}),
      pinPicker(core,'Battery ADC GPIO','hw-battery-'+core.id,bus.batteryPin,'battery',ESP_PROFILES[core.kind].adc),
      hardwareDetails('battery'+core.id,'Voltage divider',hardwareNumber('Battery divider ratio',bus.batteryDivider,v=>editBoard(core,{batteryDivider:v},'divider'),1,30),...adcAs('batteryGauge','battery'),el('p',{class:'hint',text:'Ratio = battery voltage / voltage at the ADC pin. Connect the pack through a suitable resistor divider, never directly to a GPIO.'}))));
    auxiliary.lastChild.dataset.hwRole='battery';
    const P2=sensedPack2(C,cfg.comps);
    if(P2||bus.batteryPin2>=0){   // a second pack (one for the boards): its voltage on an ADC pin of its own, reported only
      auxiliary.append(hardwareBoardCard(core,(P2?P2.name:'Second pack')+' voltage','Voltage sensor','Analog ADC · resistor divider',el('p',{class:'hw-owner',text:'Board: '+core.name}),
        pinPicker(core,'Second pack ADC GPIO','hw-battery2-'+core.id,bus.batteryPin2??-1,'battery2',ESP_PROFILES[core.kind].adc),
        hardwareDetails('battery2'+core.id,'Voltage divider',hardwareNumber('Second pack divider ratio',bus.batteryDivider2,v=>editBoard(core,{batteryDivider2:v},'divider2'),1,30),...adcAs('batteryGauge2','battery2'),el('p',{class:'hint',text:'Ratio = pack voltage / voltage at the ADC pin: 2 (two equal resistors) suits a 1S pack. The flight controller reports this pack\'s voltage in the telemetry (battery2=, flight firmware with wiring version 15); its sag correction and arming check stay on the motors\' pack.'}))));
      auxiliary.lastChild.dataset.hwRole='battery';
    }
    {   // a power monitor on the sensors' I²C bus: each channel a source's voltage and current
      const M=powerMonitor(C,cfg.comps),chip=PMON_CHIPS[bus.pmonChip]?bus.pmonChip:'',def=M&&M.def,srcs=powerSources(C,cfg.comps);
      const useChip=(id,driver)=>{const D=PMON_CHIPS[id]?pmonDef({pmonChip:id,pmonDriver:driver}):null;return {pmonChip:id,pmonDriver:D?D.driver:'',...(D&&!D.addresses.includes(bus.pmonAddress)?{pmonAddress:D.addresses[0]}:{})};};
      const chs=()=>Array.from({length:3},(_,k)=>({...((hardwareBus(computers(),core).pmonCh||[])[k]||{})}));   // (as saved now: another field may have changed since this card was drawn)
      const setCh=(k,patch)=>{const a=chs();a[k]={...a[k],...patch};editBoard(core,{pmonCh:a},'pmonCh'+k);};
      const kids=[el('p',{class:'hw-owner',text:'Board: '+core.name}),
        hardwareField('Chip',hardwareSelect('Power monitor chip','hw-pmon-chip-'+core.id,[['','None'],...Object.entries(PMON_CHIPS).map(([k,d])=>[k,d.label])],chip,v=>editBoard(core,useChip(v,bus.pmonDriver),'pmonChip')))];
      if(M){
        const how=Object.entries(def.drivers);
        if(how.length>1)kids.push(more(hardwareField('Driver',hardwareSelect('Power monitor driver','hw-pmon-driver-'+core.id,how.map(([k,d])=>[k,d.label]),M.driver,v=>editBoard(core,useChip(chip,v),'pmonDriver')))));
        kids.push(hardwareField('I²C address',hardwareSelect('Power monitor I2C address','hw-pmon-addr-'+core.id,def.addresses.map(a=>[a,'0x'+a.toString(16)+pmonPin(def,a)]),M.address,v=>editBoard(core,{pmonAddress:Number(v)},'pmonAddress'))));
        for(const ch of M.channels){
          const box=el('div',{class:'hw-fields'});
          box.append(hardwareField('Channel '+(ch.k+1)+' watches',hardwareSelect('Power monitor channel '+(ch.k+1)+' source','hw-pmon-src-'+core.id+'-'+ch.k,[['','Nothing'],...srcs.map(s2=>[String(s2.id),s2.name])],ch.src?String(ch.src.id):'',v=>setCh(ch.k,{source:v===''?'':(srcs.find(s2=>String(s2.id)===v)||{}).id??v}))));
          if(ch.src)for(const [i,f]of (def.fields||[]).entries()){const key=monitorEach(def)[i],n='Channel '+(ch.k+1)+' ',own={...f,[f.check?'check':'label']:n+(f.label||f.check||key).replace(/^[A-Z](?=[a-z ])/,x=>x.toLowerCase())};
            const node=hardwareTypeField('Power monitor','hw-pmon-'+f.id+'-'+core.id+'-'+ch.k,own,ch.set[key],v=>setCh(ch.k,{[key]:v}));box.append(f.core?node:more(node));}
          kids.push(box);
          if(ch.src)kids.push(el('p',{class:'hint',text:(def.shuntV?'Reads up to '+ch.maxA.toFixed(1)+' A ('+def.shuntV*1000+' mV across '+(+(ch.shunt*1000).toPrecision(3))+' mΩ). ':'')+(ch.use===1?'The flight controller\'s battery voltage when the battery ADC has no pin, and the current in its battery telemetry.':ch.use===2?'The second pack\'s voltage when its ADC has no pin.':'Reported only.')}));
        }
        kids.push(el('p',{class:'hint',text:'VS → 3.3 V, GND → GND, SDA → GPIO '+bus.sda+', SCL → GPIO '+bus.scl+' (shared with the sensors). '+(def.shuntV?'Each channel sits in its source\'s + lead: the source + → IN+, IN− → what it powers; the source\'s − stays on the common ground. ':'')+(typeof def.code==='string'?'Its driver goes to the board with the flight program.':'Flight firmware with wiring version 18.')+' The readings come down in the telemetry, on the Pi ("power"), and on the board\'s console ("power").'}),
          more(typeEditBtn('power',chip,t=>editBoard(core,useChip(t.id,M.driver),'pmonChip'),'hw-pmon-type-'+core.id)));
      } else kids.push(el('p',{class:'hint',text:'A chip on the I²C bus that measures each pack\'s voltage and current, an INA\'s through a shunt resistor in its + lead, and counts the charge used.'}));
      auxiliary.append(hardwareBoardCard(core,'Power monitor','Current and voltage','I²C · SDA + SCL',...kids));
      auxiliary.lastChild.dataset.hwRole='pmon';
    }
  }
  for(const b of C.boards.filter(b=>boardLinux(b.kind))){
    const bus=hardwareBus(C,b),coreB=C.boards.find(x=>x.tasks.includes('core'));
    const kids=[el('p',{class:'hw-owner',text:'Board: '+b.name})];
    kids.push(hardwareText(b.name+' flight link serial port',bus.linkPort||'/dev/serial0',v=>editBoard(b,{linkPort:v},'link')),el('p',{class:'hint',text:'GPIO UART: Pi TX 14 → ESP RX; Pi RX 15 ← ESP TX; share GND. Use a USB serial path to free these Pi pins.'}));
    const cp=coreB&&ESP_PROFILES[coreB.kind];
    if(cp){   // the flight controller's end: UART0 (the USB port's fixed pins) or a UART of its own on pins picked to be close
      const fl=fcLinkPins(C,coreB),used=new Set(hardwarePinClaims(C,cfg.comps,coreB).filter(x=>!['fcLinkTx','fcLinkRx'].includes(x.key)).map(x=>x.pin));
      const pick=()=>{const tx=cp.pins.find(p=>!used.has(p)),ins=hardwareInputPins(coreB.kind),rx=[...ins.filter(p=>!cp.pins.includes(p)),...ins].find(p=>!used.has(p)&&p!==tx);return {fcLinkTx:tx??-1,fcLinkRx:rx??-1};};
      if(cp.linkUart){
        kids.push(hardwareField(coreB.name+'’s end',hardwareSelect(coreB.name+' link UART','hw-fclink-'+coreB.id,[['usb','UART0'+(cp.usbOwn?'':', shared with the USB port')+' · GPIO '+cp.link[0]+' (TX), '+cp.link[1]+' (RX)'],['own','Pins of its own (UART1)'+(cp.usbOwn?'':' · USB stays free')]],fl.own?'own':'usb',v=>editBoard(coreB,v==='own'?{...pick(),fcLinkReset:false}:{fcLinkTx:-1,fcLinkRx:-1,fcLinkReset:true},'fcLink'))));
        if(fl.own)kids.push(pinPicker(coreB,coreB.name+' TX GPIO (→ '+b.name+' GPIO 15, RX)','hw-fclink-tx-'+coreB.id,fl.tx,'fcLinkTx',cp.pins),
          pinPicker(coreB,coreB.name+' RX GPIO (← '+b.name+' GPIO 14, TX)','hw-fclink-rx-'+coreB.id,fl.rx,'fcLinkRx',hardwareInputPins(coreB.kind)));
        kids.push(el('p',{class:'hint',text:fl.own?'Pick the GPIOs nearest the Pi\'s pins 8 and 10 to keep the wires short. Any free output works for TX; RX can also be an input-only pin ('+(cp.inOnly.length?cp.inOnly[0]+'–'+cp.inOnly[cp.inOnly.length-1]:'none on this chip')+'). Programs come this way; USB keeps the console, settings and the airframe. Needs flight firmware with link_uart (newer than 0df6c14).':cp.usbOwn?'The USB port is the chip\'s own, apart from these pins: it can stay plugged in while the Pi talks to them.':'UART0 is also the USB port: unplug USB while the Pi talks to it, or give the link pins of its own.'}));
      }else kids.push(el('p',{class:'hint',text:cp.label+' has no spare UART: the link uses UART0, GPIO '+cp.link[0]+' (TX) and '+cp.link[1]+' (RX), shared with USB.'}));
    }
    auxiliary.append(hardwareBoardCard(b,'Flight-controller link','Board link',(!bus.linkPort||bus.linkPort==='/dev/serial0')?'UART · Pi TX GPIO 14 / RX GPIO 15':'USB serial · no Pi GPIO',...kids));auxiliary.lastChild.dataset.hwRole='link-'+b.id;
  }
  const advanced=group('Board settings & custom code','Custom sensor driver code lives here. Most devices work with a built-in driver and need no code edits. ESC signal settings are under Motors & servos.');
  for(const b of C.boards){if(!b.tasks.includes('core')||!ESP_PROFILES[b.kind])continue;
    advanced.append(customDriverEditor(C,b));
  }
  const report=el('div',{class:'hw-report',role:'status',id:'hardwareReport'}),errors=new Set(),warnings=new Set();
  for(const b of C.boards){const plan=boardWiringPlan(b);plan.errors.forEach(x=>errors.add(x));plan.warnings.forEach(x=>warnings.add(x));}
  for(const msg of errors)report.append(el('p',{class:'bad',text:msg}));for(const msg of warnings)report.append(el('p',{class:'hint',text:msg}));
  if(!errors.size&&!warnings.size)report.append(el('p',{class:'hint',text:'Wiring checks passed. Install uses these saved connections.'}));
  report.append(el('p',{class:'hint',text:'Outputs and I²C sensor drivers run on the ESP that has the flight controller\'s job. Distributed outputs, Pi I²C sensor drivers and physical optical-flow drivers remain unsupported.'}));box.append(report);
  if(typeof calRender==='function')calRender();   // (the Calibration section follows the parts)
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
  const display=name+(pad?.num?' · pin '+pad.num:pad&&pad.label!==String(value)?' · '+pad.label:'')+(pad?.back?' · back pad':'');
  return hardwareField(label,el('button',{class:'btn gpio-edit',type:'button',id,value,'aria-haspopup':'dialog',
    'aria-label':'Edit '+label+' · '+display,onclick:()=>openGpioPicker(field)},
    el('span',{text:display}),el('span',{text:'Edit'})));
}

function gpioBoard(C,id){
  return C.boards.find(x=>x.id===id);
}
// Apply all assignments to one design copy, including swaps through a spare pin.
function applyPinChanges(C,changes){
  const w=C.wiring??={};w.parts??={};w.boards??={};
  for(const {field:f,value:n} of changes.values()){
    if(f.ground){f.apply(w,n);continue;}
    const k=f.key;
    const part=/^(part|imupow)(\d+)$/.exec(k);
    if(part){(w.parts[part[2]]??={})[part[1]==='part'?'pin':'powerPin']=n;continue;}
    const jp=/^part(\d+)\.(\w+)$/.exec(k);   // (a joint's second input, its encoder: motor-wiring.js jointKey)
    if(jp){(w.parts[jp[1]]??={})[jp[2]]=n;continue;}
    const own=/^spin(\d+)\.(\w+)$/.exec(k);   // (a sensor's own pin: wiring.parts[id].pins)
    if(own){const q=(w.parts[own[1]]??={});q.pins={...(q.pins||{}),[own[2]]:n};if(n<0)delete q.pins[own[2]];continue;}
    const bus=w.boards[f.board]??={};
    bus[({battery:'batteryPin',battery2:'batteryPin2'})[k]||k]=n;
  }
}
function projectedClaims(C,b,edit){
  return hardwarePinClaims(C,cfg.comps,b);
}
function gpioMap(b,field,value=field?.value,edit){
  const C=edit?.design||computers(),board=gpioBoard(C,b.id);
  if(!board)return new Map();
  const claims=projectedClaims(C,board,edit);
  const uses=boardPinUses(C,cfg.comps,board);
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
  const devices=shared?cfg.comps.filter(c=>sensorOnI2c(c)&&hardwareOwner(C,c)===b).map(c=>c.name):[];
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
    impact?el('p',{class:'gpio-impact ui-notice',text:impact}):null,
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
    editWiring(w=>Object.assign(w,design.wiring),'pin-batch-'+performance.now());
    if(!closing)onSave?.(field,get(field));
  }
  function leave(){
    if(!changes.size)return dialog.close();
    const prompt=el('dialog',{class:'gpio-confirm ui-dialog','aria-label':'Unsaved wiring changes'},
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
  const dialog=el('dialog',{class:'trace-dialog ui-dialog gpio-picker','aria-label':'Edit wiring'});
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
      const D=draft.design,board=gpioBoard(D,b.id),uses=boardPinUses(D,cfg.comps,board);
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

// A sensor's driver: the part reads its chip with it from now on (an address the driver takes, its default).
function sensorUseDriver(c,v){
  const p=hardwarePart(computers(),c,cfg.comps),defs=sensorDrivers(c);if(!defs[v])return;
  editWiring(w=>{w.parts[c.id]={...w.parts[c.id],...(c.kind==='flow'?FLOW_UNMEASURED:{}),driver:v,address:v==='custom'?(p.address||defs[v].default||0):defs[v].default??(defs[v].addresses[0]||0)};},c.id);
}
// Its drivers, under Detailed settings: each one the type has, which is in use, its code to read; a new one, or a change
// to one in code, in the type's editor (a built-in type: a copy of it, yours, that this part then uses).
const DRIVER_WHAT=(id,d)=>typeof d.code==='string'?'code':id==='custom'?'C · yours, in the firmware':id==='none'||d.id<0?'':'C · in the firmware';
function driverManager(c){
  const defs=sensorDrivers(c),p=hardwarePart(computers(),c,cfg.comps),tid=sensorTypeId(c),mine=typeof typeSource==='function'&&typeSource('sensors',tid)!=='builtin';
  const rows=Object.entries(defs).filter(([id])=>id!=='none').map(([id,d])=>{
    const on=p.driver===id,code=typeof d.code==='string';
    const view=code?UI.details({class:'fold drv-code',title:'Code'},Object.assign(UI.textarea({class:'code',id:'drvcode-'+c.id+'-'+id,rows:12,readonly:'readonly',spellcheck:'false','aria-label':d.label+' code'}),{value:d.code})):null;
    return el('div',{class:'drv-row ui-option'+(on?' on':''),'data-driver':id},
      el('div',{class:'drv-head'},el('strong',{text:d.label.replace(/ · code$/,'')}),el('span',{class:'drv-what',text:DRIVER_WHAT(id,d)}),
        el('span',{class:'hrow'},on?el('span',{class:'drv-on',text:'In use'}):UI.button({class:'btn sm','data-drv-use':id,'aria-label':'Use '+d.label,onclick:()=>sensorUseDriver(c,id)},'Use'),
          code?UI.button({class:'btn sm','data-drv-edit':id,title:mine?'Change it in the type':'Your own copy of this type, with this driver to change',onclick:()=>driverEditIn(c,id)},mine?'Edit':'Edit a copy'):null)),
      view);
  });
  return dsec('Drivers',...rows,dactions(UI.button({class:'btn sm',id:'drv-new-'+c.id,onclick:()=>driverEditIn(c,null)},'+ New driver'),typeEditBtn('sensors',tid,t=>{c.stype=t.id;undoKey='stype';},'type-edit-'+c.id)),
    mine?null:el('p',{class:'hint',text:'Built-in type: a new or changed driver goes into a copy of it, yours, that this part then uses.'}));
}
// The type's editor, at one driver (null: a new one in code): the part's own type, or a copy of a built-in one.
function driverEditIn(c,id){
  typeEditFrom('sensors',sensorTypeId(c),t=>{c.stype=t.id;undoKey='stype';});const d=TLIB.draft;
  const D=d.drivers=d.drivers||{};
  if(id==null){let n=1;while(D['code'+n])n++;id='code'+n;D[id]={label:'Driver '+n,addresses:[0x60],...driverStarter(d)};}
  TLIB['drvOpen'+id]=true;TLIB.json=JSON.stringify(d,null,1);typeLibraryRender();
  requestAnimationFrame(()=>$('#tlib-drv-code-'+id)?.closest('.tlib-driver')?.scrollIntoView({block:'start'}));
}
