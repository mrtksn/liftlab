'use strict';
// Computers inventory and assignments stay compact. Board/device wiring and installation
// open in detail dialogs.



const COMP = { built: false };
function computerDialog(id, title) {
  const body=el('div',{class:'computer-detail',id:id+'Body'}),close=UI.button({class:'btn',text:'Close',onclick:()=>$('#'+id).close()});
  const dialog=el('dialog',{class:'ask ui-dialog computer-dialog',id,'aria-labelledby':id+'Title'},el('div',{class:'dialog-toolbar'},el('h2',{id:id+'Title',text:title}),el('div',{class:'dialog-actions'},UI.button({class:'btn sm',id:id+'Undo',text:'↶ Undo','data-design-history':'undo'}),UI.button({class:'btn sm',id:id+'Redo',text:'↷ Redo','data-design-history':'redo'}),close)),body);
  return {dialog,body};
}
function buildComputers() {
  const pane=$('#paneForm');pane.textContent='';COMP.view=null;
  const section=(id,title,hint,...content)=>UI.section({class:'sec',id},el('h2',{},document.createTextNode(title+' '),el('small',{id:id+'Count'})),...(hint?[el('p',{class:'hint',text:hint})]:[]),...content);
  const list=id=>el('div',{class:'complist clist',id});
  const libBtn=UI.button({class:'btn',id:'compLibrary',type:'button',text:'Library…',title:'Every kind of device, job and setup: change them, make your own',onclick:()=>typeLibraryOpen()});
  const viewSeg=el('div',{class:'seg',role:'group','aria-label':'Show',id:'compViewSeg'},
    UI.button({type:'button','data-comp-view':'parts','aria-pressed':'true',text:'Parts',title:'The electronics as parts: pick one to close in on it',onclick:()=>{if(COMP.focus&&COMP.focus.kind==='wiring')compFocus(null);else compFocus(COMP.focus);}}),
    UI.button({type:'button','data-comp-view':'wiring','aria-pressed':'false',text:'Wiring',title:'Every wire, from the pin it leaves to the part it reaches',onclick:()=>compFocus({kind:'wiring'})}));
  const inspect=UI.button({class:'btn tog',id:'benchInspect',type:'button','aria-pressed':'false',text:'Inspect in 3D',title:'Show the electronics pulled apart in the view, or go back to watching it move',onclick:()=>{bench.want=!bench.on;benchSync();renderComputers(true);}});
  pane.append(section('computerToolsSec','Tools','',el('div',{class:'computer-tools comp-viewbar'},libBtn,viewSeg,el('span',{class:'comp-viewbar-end'},inspect,...(typeof upButton==='function'?[upButton()]:[])))),
    section('computerArchSec','Architecture','',el('div',{class:'arch-panel',id:'archPanel'})),
    section('computerBoardsSec','Boards','',list('boardList')),
    section('computerPowerSec','Power','',list('computerPower')),
    section('computerSensorsSec','Sensors','',list('computerSensors')),
    section('computerElecSec','Other electronics','',list('computerElec')),
    section('computerWiringSec','Wiring','',list('computerWiring'),list('computerLinks'),list('computerRadio')),
    section('computerOutputsSec','Motors & servos','',list('computerOutputs'),list('computerCargo')));
  COMP.detail=el('div',{class:'cdetail',id:'compDetail'},el('h3',{class:'sr-only',id:'compDetailTitle'}),el('div',{class:'computer-detail',id:'compDetailBody'}));
  pane.append(el('div',{id:'hardwareRows',hidden:true}));
  const detail=computerDialog('computerDlg','Computer details');pane.append(detail.dialog);
  detail.dialog.addEventListener('close',()=>{COMP.view=null;if(COMP.returnFocus)document.querySelector(COMP.returnFocus)?.focus({preventScroll:true});});
  COMP.built=true;applySrcTags(pane);renderComputers(true);
}

const pct = x => x < 0.01 ? '<1%' : Math.round(x * 100) + '%';
// A name typed in: saved as it is, without resetting the flight (nothing that flies depends on it).
function renameComputer(apply) {
  apply(computers()); undoKey = 'computers:name'; save();
  renderComputers(true); if (typeof renderHealth === 'function') renderHealth(true);
}
function renderComputers(full) { keepFocus(() => renderComputers1(full)); }
function renderComputers1(full) {
  if(!COMP.built)return;
  const C=computers(),sig=JSON.stringify(C)+'|'+cfg.comps.map(c=>[c.id,c.type,c.kind,c.name,c.battery,c.pack?JSON.stringify(c.pack):'',c.deviceW||0,c.elec,c.boardId,!!c.camera,c.csiBoardId,c.type==='mass'?Math.round(c.mass*1000):c.type==='joint'?[motorTypeId(c),motorSetting(c,'busId'),motorCounts(c)]:c.mtype]).join(';')+'|'+JSON.stringify([COMP.focus,bench.on])+'|'+JSON.stringify([battCfg(),typeof quietSays==='function'&&[quietSays(C),jobsPanel()?.slow]]);   // (what its program does without the ground, and whether it has a part on the Pi)
  const wsig=sig.slice(0,sig.lastIndexOf('|'));
  if(wsig!==COMP.wsig){COMP.wsig=wsig;if(typeof bench!=='undefined'&&bench.on)droneShown='';}   // (the bench redraws its wires when the wiring changes)
  if(full||COMP.sig!==sig){
    COMP.sig=sig;COMP.rendering=true;
    try{
      renderComputerList(C);
      renderHardware();
      renderComputerDetail(); robotWords($('#hardwareRows'));
    }finally{COMP.rendering=false;}
  }
}
// The list: a row per thing (a board, a power source, a sensor, another electronic part, a wire run), like
// Airframe's parts. Opening a row opens its settings under it and turns the 3D view to it (bench3d.js).
const viewKey=v=>v?v.kind+':'+(v.id??''):'';
const sameView=(a,b)=>viewKey(a)===viewKey(b);
function crow(view,attrs,tag,tagCls,name,sum,flag){
  const open=sameView(COMP.focus,view);
  const head=UI.button({class:'comp-head',type:'button','aria-expanded':String(open),'data-focus-key':'crow-'+viewKey(view)},el('span',{class:'tag ui-tag '+tagCls,text:tag}),el('span',{class:'comp-name',text:name}),el('span',{class:'comp-sum',text:sum}));
  head.addEventListener('click',()=>compFocus(open?null:view));
  return UI.card({class:'comp crow'+(open?' open sel':'')+(flag?' '+flag:''),'data-ckey':viewKey(view),...attrs},el('div',{class:'comp-top'},head));
}
const gramsOf=c=>c&&c.mass!=null?(c.mass<0.0095?(c.mass*1000).toFixed(1):Math.round(c.mass*1000))+' g':'';
// The electronic parts that aren't a computer, a sensor or a battery: a converter, a camera board…
function otherElec(C,comps=cfg.comps){
  const bodies=new Set(C.boards.map(b=>boardBodyOf(b)).filter(Boolean)),combined=new Set(C.boards.map(b=>combinedPiCamera(C,b,comps)).filter(Boolean));
  return comps.filter(c=>c.type==='mass'&&!c.battery&&(combined.has(c)||(!bodies.has(c)&&(partIsElec(c)||csiOwner(C,c,comps)))));
}
function renderComputerList(C){
  if(typeof archSync==='function')archSync(C);   // (architecture-ui.js)
  const comps=cfg.comps,count=(id,n)=>setText($('#'+id+'Count'),n?String(n):'');
  // boards
  const boards=C.boards.map(b=>{const K=BOARD_KINDS[b.kind],body=boardBodyOf(b),does=jobsSay(b,C);
    return crow({kind:'board',id:b.id},{'data-board':b.id},K.mcu?'MCU':'Linux','tag-board',b.name,[K.label,does||'nothing to do',body?gramsOf(body):robotSays('not on the airframe')].filter(Boolean).join(' · '),body?'':'virtual');});
  boards.push(crow({kind:'board',id:'ground'},{'data-board':'ground'},'Ground','tag-ground',C.ground.name,[BOARD_KINDS[C.ground.kind].label,jobsSay('ground',C)||'this end of the links'].join(' · ')));
  $('#boardList').replaceChildren(...boards);count('computerBoardsSec',C.boards.length+1);
  // power
  const srcs=powerSources(C,comps),ks=powerConsumers(C,comps);
  $('#computerPower').replaceChildren(...srcs.map(s=>{
    const on=sourceOn(C,s),mine=ks.filter(k=>(consumerSource(C,comps,k.key)||{}).id===s.id);
    const some=(f,one)=>{const n=mine.filter(f).length;return n?[(n>1&&n===ks.filter(f).length?'all ':'')+n+' '+one+(n>1?'s':'')]:[];};
    const what=[...mine.filter(k=>k.kind!=='motor').map(k=>k.name),...some(onEsc,'ESC'),...some(onJoint,'joint motor')];
    return crow({kind:'power',id:s.id},{'data-power':s.id},sourceSpec(C,s,comps).T.tag,'tag-power',s.name,sourceLabel(C,s,comps)+' · '+(on?(what.length?'powers '+what.join(', '):'powers nothing yet'):'not connected'),on&&what.length?'':'empty');
  }),...(srcs.length?[]:[crow({kind:'addpower'},{'data-power':'none'},'None','tag-power','No power',robotSays('Nothing powers the drone: add a battery in the Architecture'),'empty')]));
  count('computerPowerSec',srcs.length);
  // sensors
  const sens=comps.filter(c=>c.type==='sensor');
  $('#computerSensors').replaceChildren(...sens.map(c=>{const b=hardwareOwner(C,c),p=hardwarePart(C,c,comps),i2c=sensorOnI2c(c);
    const how=c.kind==='flow'?(p.driver==='picam'?'Pi camera':'simulated only'):p.driver==='none'?'simulated only':i2c?'I²C '+(p.address?'0x'+p.address.toString(16):'auto'):c.kind==='fix'?'serial '+(p.port||'/dev/ttyUSB0'):'';
    return crow({kind:'device',id:c.id},{'data-device':c.id},(sensorTypeOf(c)||{}).short||tagOf(c),'tag-sensor',c.name,[b?b.name:'no board',how].filter(Boolean).join(' · '),b?'':'empty');}));
  $('#computerSensorsSec').hidden=!sens.length;count('computerSensorsSec',sens.length);
  // other electronics
  const bodies=new Set(C.boards.map(b=>boardBodyOf(b)).filter(Boolean)),other=otherElec(C);
  $('#computerElec').replaceChildren(...other.map(c=>crow({kind:'part',id:c.id},{'data-part':c.id},c.camera?'Cam':'Part','tag-mass',cameraModuleName(C,c),[bodies.has(c)?'shared mass':gramsOf(c),c.deviceW>0?'draws '+c.deviceW+' W':'',csiOwner(C,c)?'CSI ribbon':c.camera?'camera':''].filter(Boolean).join(' · '))),
    ...(other.length?[]:[el('p',{class:'hint',text:'Converters, cables, a camera board: the Architecture\'s + Add has them, or mark a rigid mass in Airframe as electronics.'})]));
  count('computerElecSec',other.length);
  // wiring
  const wires=benchWires(C,comps),issues=C.boards.reduce((n,b)=>{const P=boardWiringPlan(b);return n+P.errors.length;},0)+powerIssues(C,comps).errors.length;
  $('#computerWiring').replaceChildren(crow({kind:'wiring'},{'data-wiring':''},'Wires','tag-wire','Wiring overview',wires.length+' wire'+(wires.length===1?'':'s')+(issues?' · '+issues+' problem'+(issues>1?'s':''):' · no problems'),issues?'bad':''));
  const links=boardLinks(C);$('#computerLinks').replaceChildren(...links.map(L=>crow({kind:'link',id:L.b.id},{'data-link':L.b.id},'Link','tag-wire',L.a.name+' ↔ '+L.b.name,!L.pi?'simulated link · no wiring recipe yet':(L.port==='/dev/serial0'?'UART wires':'USB serial adapter')+' · '+L.baud+' baud',L.supported?'':'empty')));
  for(const [id,filter]of [['computerOutputs',c=>['motor','joint'].includes(c.type)],['computerCargo',c=>c.type==='latch']]){
    $('#'+id).replaceChildren(...comps.filter(filter).map(c=>{const b=hardwareOwner(C,c),p=hardwarePart(C,c,comps);
      const T=c.type!=='latch'&&motorTypeOf(c),w=partWired(C,comps,c);
      return crow({kind:'device',id:c.id},{'data-device':c.id},c.type==='motor'?(p.driver==='brushed'?'FET':'ESC'):T?T.tag:'Latch','tag-'+c.type,c.name,b?b.name+' · '+w.text:'no board',w.ok?'':'empty');}));
  }
  $('#computerRadio').replaceChildren(crow({kind:'radio'},{'data-radio':'primary'},'Links','tag-wire','Links to the ground',linksOn(C).map(l=>LINK_KINDS[l.kind].label).join(', ')||'none on',boardOf('nav')&&linksOn(C).length?'':'empty'));
  count('computerWiringSec',wires.length);const outs=comps.filter(c=>['motor','joint','latch'].includes(c.type)).length;count('computerOutputsSec',outs);$('#computerOutputsSec').hidden=!outs;
  // the open row's settings, under it
  const card=COMP.focus&&$('#paneForm').querySelector('[data-ckey="'+CSS.escape(viewKey(COMP.focus))+'"]');
  if(card)card.append(COMP.detail);else{COMP.detail.remove();if(COMP.focus&&!['addpower'].includes(COMP.focus.kind)&&!COMP.rendering)COMP.focus=null;}
  $('#compViewSeg')?.querySelectorAll('[data-comp-view]').forEach(b=>b.setAttribute('aria-pressed',String((b.dataset.compView==='wiring')===(COMP.focus?.kind==='wiring'))));
  if(typeof benchBarSync==='function')benchBarSync();
}
// Open a row (null: close it). The 3D view follows; a click on a part in the view comes here too.
function compFocus(view,opt={}){
  if(view&&view.kind==='addpower'){archOpen();typeLibraryOpen({add:true,tab:'power'});return;}   // (parts come and go in the Architecture)
  const dlg=$('#computerDlg');if(dlg&&dlg.open&&COMP.view&&COMP.view.kind==='addpower')dlg.close();
  const same=sameView(COMP.focus,view);COMP.focus=view||null;
  if(view&&$('#paneForm').hidden)UI_PANELS.select('form');
  renderComputers(true);
  if(typeof benchFocus==='function')benchFocus(COMP.focus);
  if(view&&(opt.from3d||!same)){const card=$('#paneForm').querySelector('[data-ckey="'+CSS.escape(viewKey(view))+'"]');if(card)requestAnimationFrame(()=>card.scrollIntoView({block:'nearest'}));}
}
// Architecture's + Add: a board, a power source, a sensor or another part. It opens on it, to wire it and see it; a motor, a
// latch or a wheel on the airframe, where its place is; a radio with the links, on.
function compAddPick(v){
  const [what,k]=v.split(':');
  if(what==='board'){const C=JSON.parse(JSON.stringify(computers()));if(C.boards.length>=BOARD_MAX)return;const id=C.nextBoardId||Math.max(0,...C.boards.map(b=>b.id))+1;C.boards.push({id,kind:k,name:BOARD_KINDS[k].label,tasks:[]});setComputers(C,'add');renderComputers(true);archOpen({kind:'spot',id});return;}
  if(what==='power'&&powerType(k).kind==='monitor'){addMonitor(k);return;}
  if(what==='power'){COMP.addPower={kind:k};openComputerView({kind:'addpower'});return;}
  if(what==='motor'||what==='latch'){const c=addComp(what==='latch'?'latch':motorType(k).drives==='joint'?'joint':'motor');if(what==='motor')motorSwap(c,k);else{latchSwap(c,k);structural();}$('#archDlg')?.close();bench.want=false;UI_PANELS.select('air');setEditMode(true);selectComp(c.id);return;}
  if(what==='wheel'){const c=addComp(TYPES.wheels[k].body.shape==='tyre'?'wheel':'caster');wheelSwap(c,k);structural();$('#archDlg')?.close();bench.want=false;UI_PANELS.select('air');setEditMode(true);selectComp(c.id);return;}
  if(what==='radio'){linkSet(k,{on:true});dlLinksChanged();linkOpen.add(k);renderComputers(true);openLinks();return;}
  if(what==='sensor'){const c=k==='10dof'?(use10Dof(boardOf('core')),cfg.comps.find(c=>c.type==='sensor'&&c.kind==='imu')):addComp(k);renderComputers(true);archOpen({kind:'part',id:c.id});return;}
  const c=mkMass('Electronic part',0.03,0,frameDims()[2]/2+0.008,{mass:0.005,size:[0.03,0.02,0.006]});c.elec=true;c.known=true;cfg.comps.push(c);undoKey='addpart';structural();renderComputers(true);archOpen({kind:'part',id:c.id});
}
// A part's own settings (where it sits, what it weighs, its shape), as in Airframe.
// The inspector: every row's settings are built from the same few parts, always in the same order:
//   problems (only when there are some) → key facts → the main action → sections (what it is, how it's connected,
//   what it does, where it sits) → folded advanced settings → removing it, last.
// Each control appears once: a board is chosen in one place, a part's physical properties in one place.
const dfacts=(...pairs)=>el('dl',{class:'dfacts'},...pairs.filter(Boolean).map(([k,v,cls])=>el('div',{class:'dfact'+(cls?' '+cls:'')},el('dt',{text:k}),el('dd',{text:v}))));
const dlead=text=>el('p',{class:'dlead',text});
const dsec=(title,...kids)=>el('section',{class:'dsec'},el('h3',{class:'dsec-h ui-heading',text:title}),...kids.filter(Boolean));
const dfold=(key,title,...kids)=>UI.details({class:'dsec dfold',title,open:HW_UI.open.has('d:'+key),onToggle:o=>{o?HW_UI.open.add('d:'+key):HW_UI.open.delete('d:'+key);}},...kids.filter(Boolean));
const dactions=(...b)=>el('div',{class:'dactions'},...b.filter(Boolean));
const dissues=(errors=[],warnings=[])=>errors.length||warnings.length?el('div',{class:'dissues',role:'status'},...errors.map(m=>el('p',{class:'dissue ui-notice bad',text:m})),...warnings.map(m=>el('p',{class:'dissue ui-notice',text:m}))):null;
const ddanger=(...kids)=>el('div',{class:'ddanger'},...kids.filter(Boolean));
const mm=v=>Math.round(v*1000);
const put=(box,...kids)=>box.append(...kids.filter(Boolean));
const moreF=n=>{if(n)n.classList.add('more-f');return n;};   // (kept for Detailed settings)
function nameInput(value,label,id,onName){
  const i=UI.input({type:'text',value,maxlength:24,'aria-label':label,id,autocomplete:'off',spellcheck:'false'});
  i.addEventListener('change',()=>onName(i.value.trim()));
  i.addEventListener('keydown',e=>{if(e.key==='Enter')i.blur();else if(e.key==='Escape'){i.value=value;i.blur();}});
  return i;
}
// Hardware cards (hardware-ui.js) in the inspector: alone in a section they lose their title (the section names them);
// several (a board's own settings) each fold under their title, closed until opened.
function cardFolds(nodes,key,drop=''){return nodes.map(n=>{if(n.tagName==='DETAILS'){n.classList.add('dsub');const s=n.querySelector(':scope>summary');if(s&&drop)s.textContent=s.textContent.replace(drop+' · ','').replace(/^./,ch=>ch.toUpperCase());return n;}if(!n.classList||!n.classList.contains('hw-device'))return n;const t=n.querySelector(':scope>.hw-device-title'),title=t?[...t.children].map(x=>x.textContent).filter(x=>x&&x!==drop).join(' · '):'Settings',k='d:'+key+':'+title;return UI.details({class:'dsub',title,open:HW_UI.open.has(k),onToggle:o=>{o?HW_UI.open.add(k):HW_UI.open.delete(k);}},n);});}
function mounted(selector){const tmp=el('div',{});mountHardware(tmp,selector);return [...tmp.children];}
// Wires as rows: a colour for what it carries, where it goes; hover picks it out in the view, a click opens Board view.
function wireRows(wires){
  return wires.map(w=>{
    const row=UI.button({class:'wire-row','data-wire':w.id,type:'button',title:WIRE_KINDS[w.kind]||w.kind},el('i',{class:'pd-swatch pd-'+(w.kind==='power'?'v5':w.kind==='radio'?'signal':w.kind)}),el('span',{text:w.text}),el('small',{text:WIRE_KINDS[w.kind]||''}));
    // Match the overlay's pointer events so a late mouseleave cannot clear its new highlight.
    row.addEventListener('pointerenter',()=>benchHiWire(w.id));row.addEventListener('pointerleave',()=>benchHiWire(null));
    row.addEventListener('focus',()=>benchHiWire(w.id));row.addEventListener('blur',()=>benchHiWire(null));
    row.addEventListener('click',()=>{if(bench.on && bench.items.has(w.a.key) && bench.items.has(w.b.key))benchBoardView(w);else compFocus(w.view);});
    return row;
  });
}
function wireList(C){
  const wires=benchWires(C,cfg.comps),groups=new Map();
  for(const w of [...wires].sort((a,b)=>Number(b.view.kind==='link')-Number(a.view.kind==='link'))){const k=w.view.kind==='link'&&w.kind!=='radio'?'UART':w.kind==='power'?'Power':w.kind==='radio'?'Radio':(w.a.key.startsWith('board:')?(C.boards.find(b=>'board:'+b.id===w.a.key)||C.ground).name:'Other');if(!groups.has(k))groups.set(k,[]);groups.get(k).push(w);}
  const box=el('div',{class:'wire-list'});
  for(const [k,list]of groups)box.append(el('h4',{text:k}),...wireRows(list));
  if(!wires.length)box.append(el('p',{class:'hint',text:'No wires yet: give the motors and sensors a board.'}));
  if(typeof pinoutLegend==='function')box.append(pinoutLegend());
  return box;
}
// A part's own settings (its name, a camera's picture, a sensor's rate and noise, its draw): always in view.
function partSettings(c){return typeof compCard==='function'?compCard(c,{only:'part'}):null;}
// Where it sits: a line, and Edit physical properties, which puts the view back together and gives the part
// Airframe's handles, its position, mass and size under them.
function physSection(c,title='On the airframe'){
  if(!c)return null;
  const on=bench.on&&bench.phys===c.id,size=c.type==='mass'&&!c.model&&c.shape==='box'?' · '+c.size.map(mm).join('×')+' mm':'';
  const btn=UI.button({class:'btn sm'+(on?' primary':''),'data-phys':c.id,text:on?'Done':'Edit physical properties…',title:on?'Back to the exploded view':'Place it on the assembled drone with handles, and edit its mass and size',onclick:()=>{if(on)benchPhys(null);else{bench.want=true;benchSync();benchPhys(c.id);}}});
  const s=dsec(title,el('div',{class:'cpart-head'},el('span',{class:'dmeta',text:gramsOf(c)+' · at '+c.pos.map(mm).join(', ')+' mm'+size}),btn));
  s.classList.add('cpart');
  if(on){s.classList.add('phys-on');s.append(el('p',{class:'hint',text:'Drag the arrows or squares in the view to move it, the rings to turn it (Shift: fine steps).'}),compCard(c,{only:'phys'}));}
  return s;
}
function partRemove(c){for(const x of cfg.comps)if(x.parent===c.id)x.parent=c.parent??null;cfg.comps=cfg.comps.filter(x=>x!==c);openSet.delete(c.id);benchPhysEnd();COMP.focus=null;undoKey='remove'+c.id;structural();compFocus(null);}
// Where parts come and go: the Architecture, opened on this one
const inArch=view=>ddanger(UI.button({class:'btn sm','data-in-arch':view.kind+':'+view.id,text:'In the architecture…',title:'What it is wired to, and taking it off the drone',onclick:()=>archOpen(view)}));
function renderPartDetail(box,C,id){
  const c=compById(id);if(!c){detClose();return;}detTitle(cameraModuleName(C,c));
  const b=boardOfBody(c,C), pi=csiOwner(C,c);
  if (c.camera) {
    const pick=hardwareSelect('Camera ribbon','camera-csi-'+c.id,
      [['','No CSI ribbon'],...C.boards.filter(x=>boardCsi(x)).map(x=>[x.id,x.name+' · CSI'])],
      pi?.id??'',v=>{c.csiBoardId=v===''?-1:Number(v);edited(c,'csiBoardId');renderComputers(true);});
    const wires=pi?benchWires(C,cfg.comps).filter(w=>w.kind==='csi'&&w.b.key==='part:'+c.id):[];
    put(box,dsec('Camera connection',...cameraSourceFields(c,()=>edited(c,'camera'),()=>renderComputers(true)),hardwareField('Flat ribbon cable',pick),...wireRows(wires),
      b&&combinedPiCamera(C,b)===c?el('p',{class:'hint',text:'The camera and Pi share one saved mass. The lens stays at its saved mount. The dashed Pi is shown separately for wiring.'}):null));
  }
  put(box,dfacts(['Mass',gramsOf(c)],c.deviceW>0&&['Draws',c.deviceW+' W'],['Board',b?b.name:'none']),
    dsec('Part',partSettings(c),b&&combinedPiCamera(C,b)===c ? UI.button({class:'btn sm',text:'Open '+b.name+' board placement',onclick:()=>compFocus({kind:'board',id:b.id})}) : hardwareField('This part is the board',hardwareSelect('Board this part is','part-board-'+c.id,[['','No board'],...C.boards.map(x=>[x.id,x.name+' · '+BOARD_KINDS[x.kind].label])],b?b.id:'',v=>{if(v==='')linkBoardBody(b||{id:-2},'');else linkBoardBody(C.boards.find(x=>x.id===Number(v)),c.id);}))),
    physSection(c),inArch({kind:'part',id:c.id}));
}
// A board's body: the part that is it on the airframe, or Put it on the airframe.
function boardBodySection(b){
  const body=boardBodyOf(b),B=benchBody(b.kind),masses=cfg.comps.filter(c=>c.type==='mass'&&!c.battery&&!isWing(c));
  const pick=hardwareField('Its part',hardwareSelect(b.name+' part','bbody-'+b.id,[['','None: not on the airframe'],...masses.map(c=>[c.id,c.name+' · '+gramsOf(c)])],body?body.id:'',v=>linkBoardBody(b,v)));
  if(combinedPiCamera(computers(),b)) return dsec('On the airframe',
    el('p',{class:'hint',text:'The Pi and its ribbon camera share one saved mass. The camera uses the saved mount. The dashed Pi position is illustrative. Assign an existing Pi body below or add a separate one if its weight is missing.'}),
    pick,dactions(UI.button({class:'btn sm',onclick:()=>compFocus({kind:'part',id:body.id}),text:'Open camera'}),
      UI.button({class:'btn sm',onclick:()=>{placeBoardBody(b);renderComputers(true);},text:'Add separate Pi body (+'+gramsOf({mass:B.mass})+')'})));
  if(body){const s=physSection(body);s.insertBefore(pick,s.children[1]);return s;}
  return dsec('On the airframe',el('p',{class:'hint',text:'Not on the airframe: the simulation flies without its '+gramsOf({mass:B.mass})+', and the view shows it above the hub, dashed.'}),
    dactions(UI.button({class:'btn sm','data-place-board':b.id,text:'Put it on the airframe',onclick:()=>{placeBoardBody(b);renderComputers(true);}})),pick);
}
// The 5 V a board runs on: what makes it from its source, and what it draws.
function boardSupplyFields(C,x){
  const comps=cfg.comps,S=boardSupplyOf(C,x,comps),others=C.boards.filter(o=>o!==x),sx=hardwareBus(C,x);
  const pick=v=>editWiring(w=>{w.boards[x.id]={...hardwareBus(computers(),x),supply:v,conv:undefined,...(v==='board'&&!others.some(o=>o.id===sx.supplyFrom)&&others[0]?{supplyFrom:others[0].id}:{})};},x.id+'supply');
  const kinds=[...converterTypes().map(T=>T.id),...Object.keys(SUPPLY_WIRES)].filter(k=>(k!=='board'||others.length)&&(k!=='usb'||sx.supply==='usb')&&(k!=='direct'||sx.supply==='direct'||ESP_PROFILES[x.kind]));
  const f=el('div',{class:'hw-fields'},hardwareField('5 V from',hardwareSelect(x.name+' supply','pw-supply-'+x.id,[['auto','Automatic: '+supplyOf(supplyAuto(S.spec)).short],...kinds.map(k=>[k,supplyOf(k).label])],S.auto?'auto':S.kind,pick)));
  if(S.kind==='board')f.append(hardwareField('Fed from',hardwareSelect(x.name+' fed from','pw-from-'+x.id,others.map(o=>[o.id,o.name+' · '+supplyPinName(C,o)]),S.from?.id??'',v=>editWiring(w=>{w.boards[x.id]={...hardwareBus(computers(),x),supplyFrom:Number(v)};},x.id+'supplyFrom'))));
  f.append(hardwareNumber('Draw at 5 V (W)',boardWatts(C,x),v=>v>=0&&v<=50&&editWiring(w=>{w.boards[x.id]={...hardwareBus(computers(),x),watts:v};},x.id+'watts'),0,50));
  if(!S.T)return f;
  for(const d of S.T.fields||[]){const k=d.path?d.path[0]:d.id;f.append(hardwareTypeField(x.name+' '+S.T.label,'pw-conv-'+x.id+'-'+d.id,d,powerSetting(S.T,k,S.set),v=>editWiring(w=>{w.boards[x.id]={...hardwareBus(computers(),x),conv:{...S.set,[k]:v}};},x.id+'conv'+k)));}
  f.append(typeEditBtn('power',S.T.id,t=>editWiring(w=>{w.boards[x.id]={...hardwareBus(computers(),x),supply:t.id};},x.id+'supply'),'type-edit-conv-'+x.id));   // (its own settings stay: the copy has the same)
  return f;
}
// Power: a card per source (a battery on the airframe, a USB port or charger, a bench supply) with what it powers, and
// Add power. A source's detail: its specs (from a preset, then any edited), what it powers (each board, each motor's
// ESC, the servos, each part with a draw), the boards' 5 V supplies and draws, the drawing and the problems.
function setBatteryWired(c,on){editWiring(w=>{w.parts[c.id]={...w.parts[c.id],power:!!on};},'power'+c.id);}
const sourceOf=id=>powerSources(computers(),cfg.comps).find(s=>String(s.id)===String(id))||null;
// Every consumer's source written down, as it is now: from then on the power list decides, not the old rules.
function materializePower(w,C,comps){
  w.power||={};
  for(const k of powerConsumers(C,comps)){
    if(Object.prototype.hasOwnProperty.call(w.power,k.key)||(k.kind==='board'&&hardwareBus(C,k.board).supply==='board'))continue;
    const s=consumerSource(C,comps,k.key);if(s&&s.own)continue;   // (a board on its own USB port in an old design: left as it is)
    w.power[k.key]=s?s.id:'';
  }
}
function setPowered(key,id){
  editWiring(w=>{const C=computers();materializePower(w,C,cfg.comps);w.power[key]=id;
    const b=key.startsWith('board:')&&C.boards.find(x=>'board:'+x.id===key);if(b&&id!==''&&(w.boards[b.id]||{}).supply==='usb')w.boards[b.id]={...w.boards[b.id],supply:'auto'};},'power'+key);
}
// A source's settings: the main pack's are the Battery settings; another pack's are its part's; a supply's are in the
// wiring.
function setSourceSpec(s,{mass,...changes}){
  if(s.kind==='battery'){
    if(mass>0)s.part.mass=mass,delete s.part.batterySizing;   // (a size that says what it weighs)
    s.part.pack=packOwn({...packKept(computers(),s.part,cfg.comps),...changes});undoKey='pack'+s.id;syncMainPack(computers(),cfg.comps);
    recomputeProps();if(typeof refreshEnvelope==='function')refreshEnvelope();if(typeof renderMass==='function')renderMass();if(typeof renderBattery==='function')renderBattery();doReset();save();renderComputers(true);
  }else editWiring(w=>{w.sources=(w.sources||[]).map(x=>x.id===s.id?{...x,...changes}:x);},'source'+s.id);
}
// Another type for a source: a pack keeps its cells and capacity, and weighs what the new one does
function swapSource(s,id){
  const T=powerType(id);if(!T)return;
  if(s.kind==='battery'){const {cells,capacity,startSoc}=packSpec(computers(),s.part,cfg.comps);s.part.pack={type:id,cells,capacity,startSoc};setSourceSpec(s,{type:id,mass:packMass(T,cells,capacity)});}
  else editWiring(w=>{w.sources=(w.sources||[]).map(x=>x.id===s.id?{id:x.id,kind:id,name:x.name,...(powerPresets(T)[0]||[])[2]}:x);},'source'+s.id);
}
function renameSource(s,name){
  if(!name)return;
  if(s.kind==='battery'){s.part.name=name.slice(0,40);undoKey='name'+s.id;structural();renderComputers(true);}
  else editWiring(w=>{w.sources=(w.sources||[]).map(x=>x.id===s.id?{...x,name:name.slice(0,40)}:x);},'source'+s.id);
}
function removeSource(s){COMP.focus=null;editWiring(w=>{w.sources=(w.sources||[]).filter(x=>x.id!==s.id);for(const k of Object.keys(w.power||{}))if(w.power[k]===s.id)w.power[k]='';},'source'+s.id);benchFocus(null);}
// Add power: a battery (a part on the airframe, sized and weighed from the preset) or a source off the drone. With
// other sources there already, the new one powers nothing until ticked; the first powers everything.
function addPower(type,values,name){
  const T=powerType(type),C0=computers(),first=!powerSources(C0,cfg.comps).length,{mass,...set}=values;
  if(T.kind==='battery'){
    const c=addComp('battery'),P=powerSpec(T,set);c.name=name.slice(0,40);
    c.mass=+(mass||packMass(T,P.cells,P.capacity)).toFixed(4);c.batterySizing={capacity:P.capacity,cells:P.cells,mass:c.mass};
    c.pack=packOwn({...set,type});
    if(!first)editWiring(w=>{materializePower(w,C0,cfg.comps.filter(x=>x!==c));},'addpower');
    structural();powerAdded(c.id);
  }else{
    const ids=(C0.wiring&&C0.wiring.sources||[]).map(s=>s.id),id='s'+(ids.reduce((n,x)=>Math.max(n,+String(x).slice(1)||0),0)+1);
    editWiring(w=>{if(!first)materializePower(w,C0,cfg.comps);w.sources=[...(w.sources||[]),{id,kind:type,name:name.slice(0,40),...set}];},'addpower');
    powerAdded(id);
  }
}
// A power monitor for the flight controller: this chip, on the motors' pack first (its card: the pack's Voltage and current sensing)
const monitorHost=()=>{const core=boardOf('core');return core&&ESP_PROFILES[core.kind]&&(mainPack(computers(),cfg.comps)||batteryParts(cfg.comps)[0])?core:null;};
function addMonitor(id){
  const core=monitorHost(),pack=mainPack(computers(),cfg.comps)||batteryParts(cfg.comps)[0],D=pmonDef({pmonChip:id});if(!core||!D)return;
  editWiring(w=>{const B=hardwareBus(computers(),core),ch=(B.pmonCh||[]).some(c=>c&&c.source!=null&&c.source!=='')?B.pmonCh:[{source:pack.id}];w.boards[core.id]={...B,pmonChip:id,pmonDriver:'',pmonAddress:D.addresses[0],pmonCh:ch};},'pmonAdd');
  HW_UI.open.add('d:sense'+pack.id);powerAdded(pack.id);
}
const powerAdded=id=>{$('#computerDlg').close();renderComputers(true);archOpen({kind:'power',id});};
// The Add power detail: its type, a size of it, a name.
function renderAddPower(box){
  detTitle('Add power');
  const st=COMP.addPower||(COMP.addPower={}),T=powerType(st.kind)||packType(),sizes=powerPresets(T),size=sizes.find(([k])=>k===st.preset)||sizes[0],name=size?size[1]:T.label;
  box.append(el('p',{text:'Where the power comes from. A battery goes on the airframe (its mass and place are a part you can move in Airframe); a USB port or bench supply stays off the drone. Then tick what it powers.'}),
    el('div',{class:'hw-fields'},
      hardwareField('Kind',hardwareSelect('Kind','ap-kind',Object.values(TYPES.power).filter(t=>t.kind!=='monitor').map(t=>[t.id,t.label]),T.id,v=>{COMP.addPower={kind:v};renderComputerDetail();})),
      size?hardwareField(T.presets.label,hardwareSelect(T.presets.label,'ap-preset',sizes,size[0],v=>{st.preset=v;renderComputerDetail();})):null,
      hardwareText('Name',st.name||name,v=>{st.name=v;})),
    el('p',{class:'hint',text:'Every setting can be changed afterwards.'}),
    UI.button({class:'btn primary','data-add-power-go':'',text:'Add',onclick:()=>{COMP.addPower=null;addPower(T.id,size?size[2]:{},st.name||name);}}));
}
function renderPowerSource(box,C,id){
  const s=sourceOf(id);if(!s){detClose();return;}
  const comps=cfg.comps,on=sourceOn(C,s),P=sourceSpec(C,s,comps),bat=s.kind==='battery';
  detTitle(s.name);
  // what it powers, and what that draws
  const ks=powerConsumers(C,comps),list=el('div',{class:'pw-powers'}),groups=[['Boards',k=>k.kind==='board'],['ESCs',onEsc],['Joint motors',onJoint],['Other',k=>k.kind!=='board'&&k.kind!=='motor']];
  let mineA=0,motorsA=0;
  for(const [title,f]of groups){
    const g=ks.filter(f);if(!g.length)continue;
    const head=el('div',{class:'pw-powers-head'},el('b',{text:title}));
    if(g[0].kind==='motor'&&g.length>1)head.append(UI.button({class:'btn sm','data-all-of':title,text:'All '+title.toLowerCase().replace('escs','ESCs'),onclick:()=>editWiring(w=>{materializePower(w,C,comps);for(const k of g)w.power[k.key]=s.id;},'all'+title+s.id)}));
    list.append(head);
    for(const k of g){
      const cur=consumerSource(C,comps,k.key),viaPin=k.kind==='board'&&hardwareBus(C,k.board).supply==='board',mine=cur&&cur.id===s.id,a=consumerAmps(C,comps,k,P);
      if(mine&&!viaPin){if(k.kind==='motor')motorsA+=a||0;else mineA+=a;}
      const box2=UI.input({type:'checkbox',id:'pw-on-'+s.id+'-'+k.key.replace(':','-'),'data-consumer':k.key});box2.checked=!!mine;box2.disabled=viaPin||!on;
      box2.addEventListener('change',()=>setPowered(k.key,box2.checked?s.id:''));
      const note=viaPin?'from '+(boardSupplyOf(C,k.board,comps).from||{}).name+'\'s 5 V pin':cur&&!mine?'now on '+cur.name:!cur?'no power':'';
      const draw=k.kind==='motor'?(a?'up to '+a+' A':''):'≈'+(a<1?Math.round(a*1000)+' mA':a.toFixed(2)+' A');
      list.append(el('label',{class:'check pw-consumer',for:box2.id},box2,el('span',{text:k.name}),el('span',{class:'computer-meta',text:[draw,note].filter(Boolean).join(' · ')})));
    }
  }
  const amps=a=>a<1?Math.round(a*1000)+' mA':a.toFixed(2)+' A',I=powerIssues(C,comps);
  put(box,dissues([...(!cargo.power?['No power now: '+powerWhy()+'.']:[]),...I.errors],[]),
    dfacts(['Kind',P.T.label],['Voltage',bat?P.vmin.toFixed(1)+'–'+P.vmax.toFixed(1)+' V':P.volts+' V'],['Gives up to',P.maxA+' A'],['Draw',amps(mineA)+(motorsA?' · '+(mineA+motorsA).toFixed(1)+' A flat out':'')],['State',on?'connected':'not connected',on?'':'bad']));
  if(bat)put(box,dactions(UI.button({class:'btn sm'+(on?'':' primary'),'data-power-toggle':'',text:on?'Disconnect':'Connect',onclick:()=>setBatteryWired(s.part,!on)})));
  // specs
  const T=P.T,types=Object.values(TYPES.power).filter(t=>t.kind===T.kind),sizes=powerPresets(T),size=typePresetOf(T,k=>P[k]);
  const spec=el('div',{class:'hw-fields'},bat?null:hardwareText('Name',s.name,v=>renameSource(s,v)),
    types.length>1?hardwareField('Type',hardwareSelect(s.name+' type','pw-type-'+s.id,types.map(t=>[t.id,t.label]),T.id,v=>swapSource(s,v))):null,
    sizes.length?hardwareField(T.presets.label,hardwareSelect(s.name+' '+T.presets.label.toLowerCase(),'pw-preset-'+s.id,[...sizes,...(size==='custom'?[['custom','Custom']]:[])],size,v=>{const p=sizes.find(([k])=>k===v);if(p)setSourceSpec(s,p[2]);})):null,
    ...(P.main?[]:T.fields.map(f=>{const k=f.path?f.path[0]:f.id;const n=hardwareTypeField(s.name,'pw-'+s.id+'-'+f.id,f,P[k],v=>setSourceSpec(s,{[k]:v}));return f.core?n:moreF(n);})),moreF(typeEditBtn('power',T.id,t=>{if(bat)setSourceSpec(s,{type:t.id});else editWiring(w=>{w.sources=(w.sources||[]).map(x=>x.id===s.id?{...x,kind:t.id}:x);},'source'+s.id);},'type-edit-'+s.id)));   // (the main pack's: Battery, below)
  put(box,dsec('Specs',spec,el('p',{class:'hint',text:[T.note,P.main?'The main pack: the motors run on it and the flight controller reads it.':bat?'Its mass follows its size.':''].filter(Boolean).join(' ')})));
  if(bat&&P.main&&typeof batteryFields==='function')put(box,dsec('Battery',batteryFields()));
  put(box,dsec('Powers',list,el('p',{class:'hint',text:'Each source\'s − joins one common ground. A board\'s 5 V converter is set in the board\'s own settings.'}),dissues([],I.warnings)));
  if(bat){
    const sense=el('div',{});mountHardware(sense,'[data-hw-role="battery"],[data-hw-role="pmon"]');
    put(box,dfold('sense'+s.id,'Voltage and current sensing',el('p',{class:'hint',text:'Optional: lets the flight controller see this pack (low-battery warnings, thrust that stays true as it drains): a resistor divider on an ADC pin, or a power monitor for voltage and current.'}),sense));
  }
  if(typeof powerDiagramView==='function')put(box,dfold('diagram','Power diagram',powerDiagramView(C,comps)));
  if(bat)put(box,dsec('Pack',partSettings(s.part)),physSection(s.part));
  put(box,inArch({kind:'power',id:s.id}));
}
function openComputerView(view){
  if(view.kind!=='addpower'){compFocus(view);return;}   // (everything else opens in the list, with the 3D view on it)
  const dlg=$('#computerDlg');
  if(!dlg.open){
    const active=document.activeElement,card=active.closest('[data-board],[data-device],[data-radio],[data-power],[data-link]');
    const key=card&&['board','device','radio','power','link'].find(k=>Object.hasOwn(card.dataset,k));
    COMP.returnFocus=key?'#paneForm [data-'+key+'="'+CSS.escape(card.dataset[key])+'"]':active.id?'#'+CSS.escape(active.id):null;
  }
  COMP.view=view;if(!dlg.open)dlg.showModal();renderHardware();renderComputerDetail();dlg.scrollTop=0;
}
// Why a board can't be taken off ('': it can), and taking it off
const boardStays=(C,b)=>C.boards.length<2?'Keep at least one onboard board.':BOARD_KINDS[b.kind].mcu&&C.boards.filter(x=>BOARD_KINDS[x.kind].mcu).length===1?'Add another microcontroller before deleting the last one.':'';
function boardRemove(id){
  const D=JSON.parse(JSON.stringify(computers())),b=D.boards.find(x=>x.id===id);if(!b||boardStays(D,b))return;
  D.boards=D.boards.filter(x=>x!==b);if(b.tasks.includes('core'))D.unassignedCore=true;
  if(D.wiring){delete D.wiring.boards?.[id];for(const p of Object.values(D.wiring.parts||{}))if(p.board===id){pinsGo(p).pin=-1;p.board=null;}}
  if(COMP.focus?.kind==='board'&&COMP.focus.id===id){COMP.focus=null;benchFocus(null);}setComputers(D,'remove');renderComputers(true);
}
function mountHardware(box,selector){for(const n of [...$('#hardwareRows').querySelectorAll(selector)])box.append(n);}
function renderComputerDetail(){renderComputerDetail1();robotWords(COMP.detail);robotWords($('#computerDlgBody'));}
function renderComputerDetail1(){
  const dlg=$('#computerDlg');
  if(dlg&&dlg.open&&COMP.view){renderDetailInto(COMP.view,$('#computerDlgBody'),t=>{$('#computerDlgTitle').textContent=t;},()=>dlg.close());moreHere($('#computerDlgBody'),$('#computerDlgTitle'));}
  const host=$('#compDetailBody');
  if(COMP.focus&&host&&host.isConnected){renderDetailInto(COMP.focus,host,t=>{$('#compDetailTitle').textContent=t;},()=>{COMP.focus=null;setTimeout(()=>compFocus(null));});moreHere(host,$('#compDetailTitle'));}
}
// A board's own cards that stay in view: those that wire something (a voltage divider, the power monitor, the link),
// and its C driver editor while one of its sensors uses it. Its ESC set-up and timing go to Detailed settings.
const boardCardCore=(C,b,n)=>!!(n.dataset&&n.dataset.hwRole)||n.id==='hw-editor-'+b.id&&cfg.comps.some(c=>c.type==='sensor'&&hardwareOwner(C,c)?.id===b.id&&hardwarePart(C,c,cfg.comps).driver==='custom');
// A view with detailed settings (more-f) gets Detailed settings…, above its delete button.
function moreHere(host,titleEl){
  host.querySelector(':scope>.more-row')?.remove();if(!moreCount(host))return;
  const row=dactions(moreButton(()=>titleEl?titleEl.textContent:'Detailed settings',()=>[document.getElementById(host.id)],'more-'+host.id));row.classList.add('more-row');
  host.insertBefore(row,host.querySelector(':scope>.ddanger'));
}
const detTitle=t=>COMP.det&&COMP.det.title(t),detClose=()=>COMP.det&&COMP.det.close();
const planIssues=b=>{if(!b)return null;const P=boardWiringPlan(b);return dissues(P.errors,P.warnings);};
const pinShort=(C,b,g)=>{const s=boardGpioShort(C,b,g);return /^\d+$/.test(s)?'GPIO '+s:s;};
// Where a motor, a joint or a latch is wired, in a few words: { b, ok, text }
function partWired(C,comps,c){
  const b=hardwareOwner(C,c),short=g=>pinShort(C,b,g);if(!b)return{b:null,ok:false,text:'no board'};
  if(c.type==='joint')return{b,...jointWired(C,comps,c,short)};
  const pin=hardwarePart(C,c,comps).pin;return{b,ok:pin>=0,text:pin>=0?short(pin):'choose a pin'};
}
function renderDetailInto(view,box,setTitle,close){
  if(!view||!box)return;COMP.det={title:setTitle,close};box.textContent='';box.className='computer-detail';const C=computers();
  renderUndo();
  if(view.kind==='addpower'){renderAddPower(box);return;}
  if(view.kind==='power'){renderPowerSource(box,C,view.id);return;}
  if(view.kind==='part'){renderPartDetail(box,C,view.id);return;}
  if(view.kind==='wiring'){
    detTitle('Wiring');const wires=benchWires(C,cfg.comps),bad=C.boards.reduce((n,b)=>n+boardWiringPlan(b).errors.length,0)+powerIssues(C,cfg.comps).errors.length;
    put(box,dfacts(['Wires',String(wires.length)],['Boards',String(C.boards.length+1)],['Errors',bad?String(bad):'none',bad?'bad':'']));
    mountHardware(box,'#hardwareReport');   // (the checks first: problems lead, as everywhere)
    put(box,dsec('Every wire',el('p',{class:'hint',text:'Select a wire to see both ends and edit its GPIO. Green pins are available.'}),wireList(C)));
    put(box,dfold('overview','Board diagrams & the full connection list',renderWiringOverview(C)));return;
  }
  if(view.kind==='radio'){
    const b=boardOf('nav'),P=b&&boardWiringPlan(b),names=groundLinks(C).map(l=>LINK_KINDS[l.kind].label),mine=m=>names.some(n=>m.includes(n));
    detTitle('Links to the ground');
    put(box,P&&dissues(P.errors.filter(mine),P.warnings.filter(mine)),
      dfacts(...linksOn(C).map(l=>{const r=linkWiringRow(l);return [r.device,r.connection];})),
      dactions(UI.button({class:'btn sm primary',text:'Set up links…',onclick:openLinks})));
    return;
  }
  if(view.kind==='link'){
    const L=boardLinks(C).find(L=>L.b.id===view.id);if(!L){detClose();return;}detTitle(L.a.name+' ↔ '+L.b.name);
    const wires=benchWires(C,cfg.comps).filter(w=>w.view.kind==='link'&&w.view.id===L.b.id),set=el('div',{class:'dsolo'});mountHardware(set,'[data-hw-role="link-'+L.b.id+'"]');
    put(box,planIssues(L.b),dlead(L.b.name+' and '+L.a.name+' (the flight control) talk over a serial line. Every frame is checked; what the flight control does when it hears nothing is its program\'s to say.'),
      dfacts(['Transport',!L.pi?'simulated':L.port==='/dev/serial0'?'UART wires':'USB serial adapter'],L.baud&&['Speed',L.baud+' baud'],L.pi&&['Ports',L.port]),
      L.wires.length?dsec('Wires',...wireRows(wires),el('p',{class:'hint',text:'TX goes to RX both ways, and the grounds join. 3.3 V logic on both ends: no level shifter.'})):null,
      L.carries.length?dsec('What it carries',el('ul',{class:'link-wires'},...L.carries.map(t=>el('li',{text:t})))):null,
      L.note?el('p',{class:'hint',text:L.note}):null,dsec('Settings',set));
    const draw=typeof boardLinkView==='function'&&boardLinkView(C,L);if(draw)put(box,dfold('linkdraw','On the boards',draw,pinoutLegend()));
    return;
  }
  if(view.kind==='device'){
    const c=compById(view.id);if(!c){detClose();return;}detTitle(c.name);
    const b=hardwareOwner(C,c),p=hardwarePart(C,c,cfg.comps),out=['motor','joint','latch'].includes(c.type),i2c=sensorOnI2c(c),bus=b&&hardwareBus(C,b);
    const drv=c.type==='sensor'&&sensorDrivers(c)[p.driver];
    const conn=el('div',{});mountHardware(conn,'[data-hw-part="'+c.id+'"]');
    const camera=sharedFlowCamera(C,c);
    if (camera) conn.append(el('p',{class:'hint',text:'Optical flow shares the CSI ribbon with '+cameraModuleName(C,camera)+'.'}),
      ...wireRows(benchWires(C).filter(w=>w.kind==='csi'&&w.b.key==='part:'+camera.id)));

    const errs=[...(out&&b&&c.type!=='latch'&&b.id!==boardOf('core')?.id?['Only the board running the flight control drives motors and servos: move the flight control to '+b.name+', or choose that board here.']:[])];
    const J=c.type==='joint'&&jointWired(C,cfg.comps,c,g=>pinShort(C,b,g)),onBus=J&&(MOTOR_BUS_PINS[motorTypeOf(c).signal]||{}).name;
    const own=m=>m.includes(c.name)||!!onBus&&m.startsWith(onBus),P=b&&boardWiringPlan(b);
    put(box,dissues([...errs,...(P?P.errors.filter(own):[])],P?P.warnings.filter(own):[]),
      dfacts(['Board',b?b.name:'none',b?'':'bad'],
        ...(J?J.facts.map(f=>[...f,J.ok?'':'bad']):[out?['Signal',b&&p.pin>=0?pinShort(C,b,p.pin):'no pin',b&&p.pin>=0?'':'bad']:i2c?['I²C',(p.address?'0x'+p.address.toString(16):'auto address')]:c.kind==='fix'?['Port',p.port||'/dev/ttyUSB0']:c.kind==='flow'&&p.driver==='picam'?['Camera','CSI (dfb_flow)']:['Bus','simulation only'],
        i2c&&b&&['Pins','SDA '+pinShort(C,b,bus.sda).replace('GPIO ','')+' · SCL '+pinShort(C,b,bus.scl).replace('GPIO ','')],
        out?['Driver',c.type==='motor'?(p.driver==='brushed'?'MOSFET':'PWM ESC'):p.driver==='pwm'?'PWM servo':'digital']:drv&&['Driver',drv.label.replace(/ \(.*/,'')]])),
      dsec('Connection',conn),c.type==='sensor'&&Object.keys(sensorDrivers(c)).filter(k=>k!=='none').length?moreF(driverManager(c)):null);
    if(c.type==='sensor')put(box,dsec((sensorTypeOf(c)||{}).label||'Sensor',partSettings(c)),physSection(c),inArch({kind:'part',id:c.id}));
    else put(box,dsec('On the airframe',el('div',{class:'cpart-head'},el('span',{class:'dmeta',text:c.type==='joint'?'Its motor, its place and how it swings are set in Airframe.':'Its place, thrust and physics are set in Airframe.'}),UI.button({class:'btn sm',text:'Open in Airframe',onclick:()=>{bench.want=false;UI_PANELS.select('air');setEditMode(true);selectComp(c.id);}}))));
    return;
  }
  // a board
  const ground=view.id==='ground',b=ground?C.ground:C.boards.find(b=>b.id===view.id);if(!b){detClose();return;}
  const K=BOARD_KINDS[b.kind],body=!ground&&boardBodyOf(b);detTitle(b.name);
  put(box,ground?null:planIssues(b),
    dfacts(['Chip',K.label],['Does',jobsSay(ground?'ground':b,C)||'nothing'],!ground&&['On the airframe',body?gramsOf(body):'no',body?'':'muted']),
    dactions(UI.button({class:'btn sm primary',id:ground?'ginst':'binst-'+b.id,text:ground?'ESP32 radio…':'Install…',onclick:()=>openInstall(ground?'radio':b)}),
      UI.button({class:'btn sm',text:'In the architecture…',title:'What it does, what is wired to it, and taking it off the drone',onclick:()=>archOpen({kind:'spot',id:ground?'ground':b.id})})),
    dsec('Board',hardwareField('Name',nameInput(b.name,'Board name',ground?'gname':'bname-'+b.id,v=>renameComputer(D=>{const x=ground?D.ground:D.boards.find(x=>x.id===b.id);if(x)x.name=(v||K.label).slice(0,24);}))),
      hardwareField('Computer',hardwareSelect('Board kind',ground?'gkind':'bkind-'+b.id,Object.entries(BOARD_KINDS).filter(([,K])=>ground?!K.mcu:!K.groundOnly).map(([id,K])=>[id,K.label]),b.kind,v=>{const D=JSON.parse(JSON.stringify(computers()));(ground?D.ground:D.boards.find(x=>x.id===b.id)).kind=v;setComputers(D,'kind');})),
      el('p',{class:'hint',text:K.note.charAt(0).toUpperCase()+K.note.slice(1)+'.'})));
  if(ground){
    put(box,dactions(UI.button({class:'btn sm',text:'Links…',onclick:openLinks})));
    return;
  }
  {   // its wires (each opens its device), then its own hardware settings
    const mine=benchWires(C,cfg.comps).filter(w=>w.a.key==='board:'+b.id||w.b.key==='board:'+b.id);
    const own=[...mounted('[data-hw-board="'+b.id+'"]')];
    put(box,dsec('Wiring',mine.length?null:el('p',{class:'hint',text:'Nothing wired to it yet.'}),
      mine.length?UI.details({class:'dsub',title:'Its wires ('+mine.length+')',open:HW_UI.open.has('d:wires'+b.id),onToggle:o=>{o?HW_UI.open.add('d:wires'+b.id):HW_UI.open.delete('d:wires'+b.id);}},...wireRows(mine)):null,
      ...cardFolds(own,'b'+b.id,b.name).map(n=>boardCardCore(C,b,n)?n:moreF(n))));
  }
  put(box,moreF(dsec('Power',boardSupplyFields(C,b),el('p',{class:'hint',text:'Below 5 V (a 1S pack) a boost converter steps it up, above it a regulator (BEC) steps it down. Draw: what it takes at 5 V; the defaults are typical, put your own measurement in.'}))),
    boardBodySection(b));
  if(typeof boardModelSection==='function'&&(ESP_PROFILES[b.kind]||boardLinux(b.kind)))put(box,moreF(dfold('pinout'+b.id,'Pinout & board model',boardModelSection(C,b,editWiring))));
}
