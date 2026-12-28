'use strict';
// The screens. Rooms: every recording, by its photo. Record: the camera, the live map, one button. Room: the 3D view and
// one panel (next step, results, use, fix). Two more sit one level behind: Pipeline (a room with its editor open,
// graph.js) and Setup (a sheet over any screen). ui.js draws the room; this file decides what is on the page.
//
// The address says where you are: #rooms, #record, #room=<id>, #room=<id>/pipeline. Everything about the rooms comes
// from the server (/rooms, rooms.py): what is built, what it needs, and the one next step.

const embedded=!!liftlabWindow();
const ADDRESS_KEY='liftlab.survey.companion';          // (LiftLab reads it too, js/room-survey.js)
let route={screen:'rooms'}, online=null, misses=0;

const clock=s=>Math.floor(s/60)+':'+String(Math.floor(s%60)).padStart(2,'0');
function make(tag,props={},...children){
  const node=document.createElement(tag);
  for(const [k,v] of Object.entries(props)){
    if(k==='class')node.className=v;else if(k==='data')Object.assign(node.dataset,v);
    else if(k in node)node[k]=v;else node.setAttribute(k,v);
  }
  node.append(...children.filter(c=>c!=null&&c!==false));return node;
}
// Draw a part again only when what it shows has changed, so a focused button or an open menu stays.
const drawn=new WeakMap();
function changedFor(host,...facts){
  const key=JSON.stringify(facts);
  if(drawn.get(host)===key)return false;
  drawn.set(host,key);return true;
}
// What went wrong, under the bar (in Setup, on its sheet).
function problem(text){
  if($('setup').open)$('setupSay').textContent=text;
  $('error').hidden=!text||$('setup').open;$('error').firstElementChild.textContent=text;
}
$('error').lastElementChild.onclick=()=>problem('');
let toastTimer=0;
function toast(text,label,action){
  const [say,button]=$('toast').children;
  say.textContent=text;button.textContent=label;button.onclick=()=>{$('toast').hidden=true;action();};
  $('toast').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>{$('toast').hidden=true;},9000);
}

// A small menu under its button ({label, act} or {label, href, file}); .mb is the button's box.
let openedMenu=null;
function closeMenu(focus=false){
  if(!openedMenu)return false;
  const {menu,button}=openedMenu;openedMenu=null;menu.remove();button.setAttribute('aria-expanded','false');
  if(focus)button.focus();return true;
}
function toggleMenu(button,items){
  if(openedMenu?.button===button){closeMenu(true);return;}
  closeMenu();
  const menu=make('div',{class:'ui-pop mb-menu',role:'menu'},...items.map(item=>{
    const node=item.href?make('a',{class:'ui-menu-item',href:item.href,download:item.file||'',role:'menuitem'},item.label)
      :make('button',{class:'ui-menu-item',type:'button',role:'menuitem'},item.label);
    node.addEventListener('click',()=>{closeMenu();item.act?.();});return node;
  }));
  menu.onkeydown=e=>{
    const step={ArrowDown:1,ArrowUp:-1}[e.key];if(!step)return;
    e.preventDefault();const all=[...menu.children];all[(all.indexOf(document.activeElement)+step+all.length)%all.length].focus();
  };
  button.parentElement.append(menu);button.setAttribute('aria-expanded','true');openedMenu={menu,button};
  menu.firstElementChild?.focus();
}
addEventListener('pointerdown',e=>{if(openedMenu&&!openedMenu.button.parentElement.contains(e.target))closeMenu();},true);

// Where you are --------------------------------------------------------------------------------------------------------
function readRoute(hash){
  const at=decodeURIComponent(hash.replace(/^#/,'')),room=/^room=([A-Za-z0-9_.-]+)(\/pipeline)?$/.exec(at);
  return room?{screen:room[2]?'pipeline':'room',id:room[1]}:{screen:at==='record'?'record':'rooms'};
}
const routeHash=r=>r.id?'#room='+encodeURIComponent(r.id)+(r.screen==='pipeline'?'/pipeline':''):'#'+r.screen;
function go(next,replace=false){
  const hash=routeHash(next);
  // (inside LiftLab the browser's Back belongs to LiftLab)
  if(location.hash!==hash)history[embedded||replace?'replaceState':'pushState'](null,'',hash);
  show(next);
}
addEventListener('popstate',()=>show(readRoute(location.hash)));
const inRoom=()=>['room','pipeline'].includes(route.screen);
let openedRoom=null, loadingRoom=null;                   // the walk the server has open for this page; the one it is opening
function show(next){
  const was=route,sameRoom=was.id&&was.id===next.id;
  route=next;
  closeMenu();problem('');
  if(!sameRoom){
    pauseReplay();setInspect(false);setSize(false);setPhotoSize(false);
    if(editingLevel)editOrientation(false,false);
    openRow='';worldAfter=null;$('worldSay').hidden=true;
  }
  // One 3D view, on whichever screen shows a map. What it held belongs to the other one: read again.
  const slot=$(next.screen==='record'?'liveMapSlot':'roomMapSlot');
  if($('mapViewport').parentElement!==slot){slot.append($('mapViewport'));forgetMap();}
  else if(!sameRoom&&next.id&&next.id!==timelineRun)forgetMap();
  if(!inRoom())openedRoom=null;
  if(next.screen==='record'){wantCamera=true;downSince=0;}
  showScreen();
  if(state)screenState(state);
  refresh().catch(()=>{});
}
function showScreen(){
  document.body.dataset.screen=online?route.screen:online===null?'start':'offline';
  $('mapViewport').dataset.live=route.screen==='record';
}
function forgetMap(){
  version=-1;timelineRun=undefined;model=null;timeline=[];replay=false;droneView=false;fittedMap='';timelineMarks=[];posesByFrame=new Map();
  preset=graph=null;results.clear();sceneTicket++;scene={layers:[],feeds:[],replayViews:[],panels:[]};
  showTypePanels([]);resetTracking();updateCamera();updateGaps();
}
// Whether the map and the recording the server has open are what this screen shows.
function mapWanted(){
  if(route.screen==='record')return state.recording;
  return inRoom()&&!state.recording&&state.run===route.id&&!loadingRoom;
}
async function openRoom(id){
  loadingRoom=id;
  const opened=await act('load',{name:id});
  loadingRoom=null;
  if(route.id!==id)return;
  if(opened)openedRoom=id;else {const why=$('error').firstElementChild.textContent;go({screen:'rooms'},true);problem(why);return;}
  refresh().catch(()=>{});
}
// Back one level: what is open over the screen first, then the screen itself. False at the top.
function back(){
  if(closeMenu(true))return true;
  if($('setup').open){$('setup').close();return true;}
  if(editingLevel){editOrientation(false,false);return true;}
  if(!$('sizePanel').hidden){setSize(false);return true;}
  if(!$('inspectPanel').hidden){setInspect(false);return true;}
  if(!online||route.screen==='rooms')return false;
  go(route.screen==='pipeline'?{screen:'room',id:route.id}:{screen:'rooms'});return true;
}
function backOrClose(){if(!back()&&embedded)parent.postMessage({type:'liftlab-survey-close'},location.origin);}
addEventListener('keydown',e=>{
  if(e.key!=='Escape'||e.defaultPrevented||e.target.closest?.('dialog'))return;
  e.preventDefault();
  if(e.target.matches?.('input:not([type=range],[type=checkbox]),textarea'))e.target.blur();else backOrClose();
});
$('barBack').onclick=back;
$('barClose').onclick=()=>parent.postMessage({type:'liftlab-survey-close'},location.origin);
let setupWanted=null;                                    // (LiftLab asked for a part of Setup before the server answered)
if(embedded){
  $('barClose').hidden=$('serverTab').hidden=false;
  addEventListener('message',e=>{
    if(e.source!==parent||e.origin!==location.origin)return;
    if(e.data?.type==='liftlab-survey-back')backOrClose();
    if(e.data?.type==='liftlab-survey-made'){sayWorld('');act('world-sent',{name:e.data.room}).then(readRooms);}
    if(e.data?.type==='liftlab-survey-setup'){if(online)openSetup(e.data.part);else setupWanted=e.data.part;}
  });
  parent.postMessage({type:'liftlab-survey-ready'},location.origin);
}

// The bar: where you are, and what stays true on every screen (the recording, the camera).
function renderBar(){
  const s=state,room=roomOf(route.id),at=online?route.screen:'rooms';
  const name=room?roomName(room):'Room';
  $('barBack').hidden=at==='rooms';
  $('barBack').textContent='‹ '+(at==='pipeline'?name:'Rooms');
  const title=$('barTitle');
  if(!title.querySelector('input')&&changedFor(title,at,name,!!room)){
    title.replaceChildren(at==='room'&&room?make('button',{class:'ui-link',type:'button',title:'Rename',onclick:()=>rename(title,room)},name)
      :{rooms:'Room Survey',record:'New survey',room:name,pipeline:'Pipeline'}[at]);
    document.title=(at==='rooms'?'':title.textContent+' · ')+'Room Survey · LiftLab';
  }
  $('barMeta').textContent=at==='room'&&room?roomMeta(room):at==='pipeline'?shownName():'';
  $('barRecording').hidden=!online||!s?.recording||at==='record';
  if(s?.recording)$('barTime').textContent=(s.following?.state==='lost'?'Lost, ':'Recording ')+clock(s.seconds);
  const camera=cameraState(s),chip=$('barCamera');
  chip.hidden=!online;chip.firstElementChild.className='ui-dot '+camera.dot;chip.lastElementChild.textContent='Camera '+camera.word.toLowerCase();
}
$('barRecording').onclick=()=>go({screen:'record'});
$('barCamera').onclick=()=>openSetup('camera');
$('barSetup').onclick=()=>openSetup();

// The server: read twice a second. When it doesn't answer, the page says how to start it and goes on by itself.
async function poll(){
  if(!seen())return setTimeout(poll,450);
  try{
    if(!active)await update();
    misses=0;
    if(!online){online=true;showScreen();screenState(state);}
  }catch(e){
    if(online!==false&&++misses>=(online===null?1:3)){online=false;showScreen();renderOffline();renderBar();}
  }finally{setTimeout(poll,450);}
}
// (closed in LiftLab the page stays loaded, where it was, and asks for nothing)
const seen=()=>!document.hidden&&document.body.getClientRects().length>0;
const serverAddress=()=>API||location.origin;
function renderOffline(){
  $('offlineSay').textContent='Waiting for '+serverAddress().replace('http://','');
  $('offlineWhy').textContent=location.protocol==='file:'
    ?'This page is opened as a file, and the server only answers pages from a web address. Open LiftLab from its site, or run python3 -m http.server in its folder and open http://localhost:8000.'
    :'The browser may be asking whether this site can reach your local network. If you allowed that, start the server with --origin '+location.origin+' so it accepts this page.';
}
$('offlineCopy').onclick=async()=>{
  try{await navigator.clipboard.writeText($('offlineCommand').textContent);$('offlineCopy').textContent='Copied';}
  catch{getSelection().selectAllChildren($('offlineCommand'));$('offlineCopy').textContent='Selected';}
  setTimeout(()=>{$('offlineCopy').textContent='Copy';},2000);
};
$('offlineAddress').onclick=()=>openSetup('server');

// After every state the server sends (ui.js readState).
let roomsKey='', recordingRun=null, finishing=false;     // the walk being recorded; whether Finish was pressed
function screenState(s){
  if(online===null){online=true;route=readRoute(location.hash);if(!location.hash)history.replaceState(null,'',routeHash(route));
    if(route.screen==='record'){wantCamera=true;$('liveMapSlot').append($('mapViewport'));}showScreen();}
  const key=[s.version,s.notesVersion,s.recording,s.run,s.busy].join();
  if(roomsKey!==key){roomsKey=key;readRooms().catch(()=>{roomsKey='';});}
  if(inRoom()&&!loadingRoom){
    if(s.run===route.id&&!s.recording)openedRoom=route.id;
    else if(openedRoom===route.id&&s.run&&!s.recording)return go({screen:route.screen,id:s.run},true);   // (another page opened another room)
    else if(openedRoom!==route.id||!s.run)openRoom(route.id);                      // (a restarted server has none open)
  }
  renderBar();
  if(route.screen==='record')renderRecord(s);
  if(setupWanted){openSetup(setupWanted);setupWanted=null;}
  // A recording that ends by itself (the camera dropped out) is kept: say so, and where it is.
  if(s.recording)recordingRun=s.run;
  else if(recordingRun){const run=recordingRun;recordingRun=null;if(!finishing)toast('The camera stopped. The recording is saved.','Open',()=>go({screen:'room',id:run}));}
  if($('setup').open)renderSetup(s);
  if(inRoom())sayEmpty();
}

// Rooms ----------------------------------------------------------------------------------------------------------------
let roomList=[], readingRooms=null, readAgain=false, wasBuilding=new Map();
const roomOf=id=>roomList.find(r=>r.id===id);
function readRooms(){
  if(readingRooms){readAgain=true;return readingRooms;}  // (what is being read may be older than what just changed)
  return readingRooms=(async()=>{
    let read;
    do{
      readAgain=false;
      const response=await fetch(API+'/rooms');
      if(!response.ok)throw Error('Could not read the rooms.');
      read=await response.json();
    }while(readAgain);
    roomList=read;
    const before=wasBuilding;wasBuilding=new Map(roomList.filter(r=>r.building).map(r=>[r.id,r.building.preset||'']));
    renderRooms();renderBar();renderRoom();
    for(const [id,made] of before)if(!wasBuilding.has(id))built(id,made);
  })().finally(()=>{readingRooms=null;});
}
function roomName(room){
  if(room?.name)return room.name;
  if(!room?.started)return room?.id||'Room';
  const at=new Date(room.started),year=at.getFullYear()!==new Date().getFullYear();
  return at.toLocaleDateString('en-GB',{day:'numeric',month:'short',...(year?{year:'numeric'}:{})})+', '+
    String(at.getHours()).padStart(2,'0')+':'+String(at.getMinutes()).padStart(2,'0');
}
const roomMeta=r=>clock(r.seconds)+', '+(r.map&&!r.partial?Math.round(100*r.mapped)+'% mapped':'no map yet');
const percent=b=>b.fraction==null?'':Math.round(100*b.fraction)+'%';
// The next step in words: its short name on a card, its name, why, and its button.
function nextWords(room){
  const step=room.next,liftlab=embedded;
  if(!step)return {card:'Its LiftLab map is made'};
  return {
    map:{card:'build the map',name:'Build the map',why:room.partial?'Only the map from the recording is there.':'From '+room.photos+' photos.',button:'Build'},
    size:{card:'set its size',name:'Set the size',why:(room.unused.size?'The '+room.unused.size+' m you marked is where the map has a gap. ':'')+'Mark two places and how far the camera moved between them.',button:'Set size'},
    level:{card:'level it',name:'Level the room',why:'Turn it until the floor is flat.',button:'Level'},
    result:{card:'build '+(step.label||'').toLowerCase(),name:'Build '+(step.label||'').toLowerCase(),why:step.about+'.',button:'Build'},
    needs:{card:(step.label+': '+step.needs).toLowerCase(),name:'Build '+(step.label||'').toLowerCase(),why:step.help},
    world:{card:'create its LiftLab map',name:'Create its LiftLab map',why:liftlab?'To fly in this room in the simulator.':'Open Room Survey from LiftLab to fly in this room in the simulator.',button:liftlab?'Create LiftLab map':''}
  }[step.id];
}
const cards=new Map();
function renderRooms(){
  $('newSurvey').textContent=state?.recording?'Back to recording':'New survey';
  $('roomsEmpty').hidden=roomList.length>0;$('roomsScreen').classList.toggle('empty',!roomList.length);
  const known=new Set(roomList.map(r=>r.id));
  for(const [id,card] of cards)if(!known.has(id)){card.remove();cards.delete(id);}
  roomList.forEach((room,i)=>{
    let card=cards.get(room.id);
    if(!card){card=make('article',{class:'room-card'});cards.set(room.id,card);}
    if($('roomCards').children[i]!==card)$('roomCards').insertBefore(card,$('roomCards').children[i]||null);
    const {results,marks,...facts}=room;
    if(card.querySelector('input,.mb-menu')||!changedFor(card,facts,embedded))return;
    const words=room.broken||room.recording?null:nextWords(room),b=room.building;
    const line=room.recording?make('span',{class:'room-next'},make('i',{class:'ui-dot bad'}),' Recording')
      :room.broken?make('span',{class:'room-next bad'},'Can\'t be read: '+room.broken)
      :b?make('span',{class:'room-next'},'Building'+(percent(b)?' '+percent(b):''),make('i',{class:'ui-meter'+(b.fraction==null?' busy':'')},make('b',{style:'width:'+100*(b.fraction??.3)+'%'})))
      :room.failed?make('span',{class:'room-next bad'},room.failed)
      :make('span',{class:'room-next'},(room.next?'Next: ':'')+words.card);
    const photo=make('img',{crossOrigin:'anonymous',alt:'',loading:'lazy',src:API+'/photo.jpg?'+new URLSearchParams({run:room.id,map:room.index||''})});
    photo.onerror=()=>photo.remove();
    const title=make('strong',{},roomName(room));
    const open=make('button',{class:'room-open',type:'button',disabled:!!room.broken,onclick:()=>{
      if(room.recording)go({screen:'record'});
      else if(state.recording)problem('Finish the recording to open another room.');
      else go({screen:'room',id:room.id});
    }},make('span',{class:'room-photo'},photo),title);
    const more=make('button',{class:'icon-btn room-more',type:'button','aria-label':'More for '+roomName(room),'aria-haspopup':'menu','aria-expanded':'false'},'⋯');
    more.onclick=()=>toggleMenu(more,[
      {label:'Rename',act:()=>rename(title,room)},
      {label:'Download',href:API+'/walk.zip?'+new URLSearchParams({run:room.id}),file:room.id+'.zip'},
      {label:'Move to trash',act:()=>trash(room)}]);
    card.replaceChildren(open,make('div',{class:'room-line'},make('span',{},roomMeta(room)),
      room.recording?null:make('div',{class:'mb'},more)),line);
  });
}
$('newSurvey').onclick=()=>go({screen:'record'});
function rename(title,room){
  const input=make('input',{type:'text',class:'room-rename',value:room.name||'',placeholder:roomName({...room,name:''}),maxLength:60,'aria-label':'Name'});
  let done=false;
  const finish=async save=>{
    if(done)return;done=true;
    const name=input.value.trim(),now=roomOf(room.id)||room,changed=save&&name!==(room.name||'');
    if(changed)now.name=name||null;
    input.remove();drawn.delete(title);for(const card of cards.values())drawn.delete(card);
    renderRooms();renderBar();
    if(changed&&!await act('rename',{name:room.id,title:name}))readRooms().catch(()=>{});
  };
  input.onkeydown=e=>{e.stopPropagation();if(e.key==='Enter')finish(true);if(e.key==='Escape')finish(false);};
  input.onclick=e=>{e.stopPropagation();e.preventDefault();};
  input.onkeyup=e=>{if(e.key===' ')e.preventDefault();};
  input.onblur=()=>finish(true);
  // (a text field can't sit inside the card's button: it takes the name's place beside it)
  const card=title.closest('.room-card');
  if(card){title.hidden=true;card.querySelector('.room-open').after(input);}else title.replaceChildren(input);
  input.focus();input.select();
}
async function trash(room){
  const gone=await act('delete',{name:room.id});
  if(gone)toast(roomName(room)+' is in the trash','Undo',()=>act('restore',{trashed:gone.trashed}));
}

// Record ---------------------------------------------------------------------------------------------------------------
let wantCamera=false, downSince=0, cameraWhy='';         // cameraWhy: why it is off, kept while trying again
function cameraState(s){
  if(!s)return {word:'Off',dot:''};
  if(s.fresh||s.connection==='Disconnected')cameraWhy='';
  else if(!['Connecting','Live'].includes(s.connection))cameraWhy=s.connection;
  if(s.fresh)return {word:'On',dot:'good',note:s.fps+' fps'};
  if(s.connection==='Connecting')return cameraWhy?{word:'Off',dot:'bad',why:cameraWhy}:{word:'Connecting',dot:'warn'};
  if(s.connection==='Live')return {word:'Waiting',dot:'warn',why:'Connected. No pictures yet.'};
  return s.connection==='Disconnected'?{word:'Off',dot:''}:{word:'Off',dot:'bad',why:s.connection};
}
function checksOf(s){
  const camera=cameraState(s),yes=(ok,word,note)=>({dot:ok?'good':'',word,note});
  return [['Camera','camera',{...camera,note:camera.why?'':camera.note}],
    ['Distance','sensors',yes(s.fresh&&s.tofRaw!=null,s.fresh&&s.tofRaw!=null?'On':'Off',s.fresh&&s.tofHz?s.tofHz+' per second':'')],
    ['Motion','sensors',yes(s.fresh&&s.motionFresh,s.fresh&&s.motionFresh?'On':'Off')],
    ['Lens','lens',yes(s.calibrated,s.calibrated?'Calibrated':'Own estimate')]];
}
function renderRecord(s){
  const connected=['Live','Connecting'].includes(s.connection),camera=cameraState(s);
  // The camera connects by itself, and again when it drops (unless you disconnected it in Setup).
  if(connected||s.fresh)downSince=0;
  else if(wantCamera&&!active){
    downSince||=Date.now();
    if(s.connection==='Disconnected'||Date.now()-downSince>5000){downSince=Date.now();act('connect');}
  }
  $('preview').hidden=!s.fresh;$('previewMarks').hidden=!s.fresh;
  const wait=$('cameraWait');wait.hidden=s.fresh;
  if(!s.fresh&&changedFor(wait,camera,wantCamera)){
    const [title,why,setup]=wait.children;
    title.textContent=camera.word==='Connecting'?'Connecting to the camera':camera.word==='Waiting'?'Waiting for the first picture':wantCamera?'No camera yet':'Camera off';
    why.textContent=camera.word==='Off'?[camera.why?.replace(/([^.!?…])$/,'$1.'),wantCamera&&'Trying again by itself.'].filter(Boolean).join(' '):'';
    setup.hidden=camera.word!=='Off';
  }
  if(changedFor($('checks'),checksOf(s)))$('checks').replaceChildren(...checksOf(s).map(([name,part,check])=>
    make('button',{class:'row',type:'button',title:'Setup',onclick:()=>openSetup(part)},make('span',{},make('i',{class:'ui-dot '+check.dot}),name),
      make('small',{},[check.word,check.note].filter(Boolean).join(', ')))));

  const f=s.following,lost=f?.state==='lost',follow=$('followState');
  if(changedFor(follow,f?.state,s.recording))follow.replaceChildren(...!s.recording?[]:
    [make('i',{class:'ui-dot '+(lost?'bad':f?.state==='following'?'good':'')}),lost?'Lost':f?.state==='following'?'Following':'Starting']);
  if(!s.recording&&model&&!finishing)forgetMap();          // (an ended recording's map is in its room)
  if(lost&&$('lost').hidden)$('lostView').src=API+'/followed.jpg?t='+Date.now();
  $('lost').hidden=!lost;
  sayEmpty();

  const button=$('record');
  button.textContent=s.recording?'Finish':'Record';button.disabled=!s.recording&&!s.fresh;
  if(changedFor($('recordNow'),s.recording,clock(s.seconds),s.frames))$('recordNow').replaceChildren(...!s.recording?[]:
    [make('i',{class:'ui-dot bad'}),make('strong',{},clock(s.seconds)),make('span',{},s.frames+' photos')]);
  $('levelStartRow').hidden=s.recording||!s.fresh;
  renderMark(s);
}
$('record').onclick=async()=>{
  if(state.recording){
    const run=state.run;finishing=true;
    if(await act('stop'))go({screen:'room',id:run},true);
    finishing=false;
    return;
  }
  if(!$('levelStart').checked)return act('start');
  const angles=mountAngles();
  if(!angles)return openSetup('mount','Set the camera\'s angles to start on a level surface.');
  return act('start',{level:angles});
};
$('cameraWait').lastElementChild.onclick=()=>openSetup('camera');

// A known distance, marked as you walk: one end, the other end, the metres between them.
function renderMark(s){
  const host=$('markDistance'),{A,B,metres}=s.refs||{};
  if(!s.recording){if(changedFor(host,null))host.replaceChildren();return;}
  if(!changedFor(host,A,B,metres))return;
  const button=(label,action,cls='')=>make('button',{type:'button',class:cls,onclick:()=>action()},label);
  if(!A)host.replaceChildren(button('Mark a distance',()=>act('A')));
  else if(!B)host.replaceChildren(make('span',{},'One end marked. Walk straight to the other.'),button('Mark the other end',()=>act('B')),button('Cancel',()=>act('cancel-marks'),'ui-link'));
  else if(!metres){
    const input=make('input',{type:'number',min:'0.01',step:'0.01',required:true,'aria-label':'Metres between the two ends',inputMode:'decimal'});
    const form=make('form',{},make('span',{},'How far apart?'),input,make('span',{},'m'),make('button',{class:'primary'},'Set'),button('Cancel',()=>act('cancel-marks'),'ui-link'));
    form.onsubmit=e=>{e.preventDefault();act('metres',{metres:input.valueAsNumber});};
    host.replaceChildren(form);input.focus();
  }else host.replaceChildren(make('span',{},metres+' m marked'),button('Mark again',()=>act('cancel-marks'),'ui-link'));
}

let previewPending=false;
$('preview').onload=()=>{previewPending=false;drawFollowed();};
$('preview').onerror=()=>{previewPending=false;};
setInterval(()=>{
  if(online&&route.screen==='record'&&state?.fresh&&seen()&&!previewPending){previewPending=true;$('preview').src=API+'/preview.jpg?t='+Date.now();}
},125);
// Green squares on what the picture shares with the walk.
function drawFollowed(){
  const plot=$('previewMarks'),image=$('preview'),w=plot.clientWidth,h=plot.clientHeight,d=devicePixelRatio;
  if(!w||!image.naturalWidth)return;
  plot.width=w*d;plot.height=h*d;
  const f=state?.following;
  if(f?.state!=='following')return;
  const g=plot.getContext('2d'),scale=Math.min(w/image.naturalWidth,h/image.naturalHeight);
  g.scale(d,d);g.translate((w-image.naturalWidth*scale)/2,(h-image.naturalHeight*scale)/2);
  g.strokeStyle=tone('--good');g.lineWidth=1.5;
  for(const [x,y] of f.pixels||[])g.strokeRect(x*scale-3,y*scale-3,6,6);
}

// What an empty 3D view says.
function sayEmpty(){
  const s=state,room=roomOf(route.id);let text='';
  if(route.screen==='record')text=!s.recording?'The map grows here as you walk':s.hasMap?'':s.keys<s.firstMap?'First map after '+s.firstMap+' views, '+s.keys+' so far':'Building the first map';
  else if(room?.building&&(!room.map||room.partial||graph&&!scene.layers.length))text=room.building.message;
  else if(loadingRoom||version<0)text='Opening';
  else if(!s.hasMap)text='No map yet';
  else if(graph&&!scene.layers.length&&!pipelineRunning)text=route.screen==='pipeline'?'Run to the viewer to see this pipeline':'';
  if($('mapempty').textContent!==text)$('mapempty').textContent=text;
}

// Room -----------------------------------------------------------------------------------------------------------------
let openRow='', worldAfter=null;                         // a result opened to build; the room whose LiftLab map waits for its surfaces
const shownPreset=()=>graph?$('pipelinePreset').value:null;
function shownName(){
  const name=shownPreset();
  return name===null?'':roomOf(route.id)?.results.find(r=>r.preset===name)?.label||name||'Edited';
}
function build(row){
  openRow='';
  const room=roomOf(route.id);
  if(room){room.building={message:'Starting',preset:row.preset,fraction:null};room.failed=null;renderRoom();}
  return act('build-result',{name:route.id,preset:row.preset}).then(started=>{if(!started)readRooms().catch(()=>{});return started;});
}
function needsAction(row){
  const help=row.needs.help;
  return row.needs.id==='size'?{help,label:'Set size',act:()=>setSize(true)}:row.needs.id==='map'?{help,label:'Build the map',act:()=>build(row)}
    :row.needs.id==='pipeline'?{help,label:'How it\'s made',act:()=>howItsMade(row)}:!row.needs.url?{help}:{help,href:row.needs.url,label:'Get '+row.needs.label.replace(/^Needs /,'')+' ↗'};
}
async function howItsMade(row){
  if(row&&shownPreset()!==row.preset)await showPreset(row.preset);
  go({screen:'pipeline',id:route.id});
}
function renderRoom(){
  const room=roomOf(route.id);
  if(!inRoom()||!room||room.recording||!room.results)return;
  const b=room.building,step=room.next,words=nextWords(room);
  if(changedFor($('nextStep'),room.id,b,step,room.failed,embedded,words)){
    const label=text=>make('span',{class:'ui-label'},text),name=text=>make('strong',{},text);
    const button=(text,action)=>make('button',{type:'button',class:'primary',onclick:action},text);
    const row=room.results.find(r=>r.preset===b?.preset);
    $('nextStep').replaceChildren(...(b?[label('Building'),name(row&&room.map?row.label:'The map'),
        make('i',{class:'ui-meter'+(b.fraction==null?' busy':'')},make('b',{style:'width:'+100*(b.fraction??.3)+'%'})),make('span',{class:'hint steady one'},b.message)]
      :[...(room.failed?[make('p',{class:'ui-notice bad'},room.failed)]:[]),
        ...(step?[label('Next step'),name(words.name),make('span',{class:'hint'},words.why),words.button?button(words.button,()=>takeStep(room)):null]
          :[label('Done'),name('Its LiftLab map is made'),make('span',{class:'hint'},'Create it again after a change.')])]).filter(Boolean));
  }
  const shown=shownPreset(),list=$('resultList');
  const extra=shown!==null&&!room.results.some(r=>r.preset===shown)?[{preset:shown,label:shown||'Edited pipeline',about:'',state:'ready',extra:true}]:[];
  if(changedFor(list,room.results,b,shown,openRow,extra))list.replaceChildren(...[...room.results,...extra].map(r=>{
    const isShown=r.preset===shown&&(r.state==='ready'),making=b?.preset===r.preset,mapping=b&&!b.preset;
    const word=making?percent(b)||'Building':isShown?'Shown':r.state==='ready'?'Ready':r.state==='build'?'Build':mapping&&r.needs.id==='map'?'Waiting':r.needs.label;
    const open=openRow===r.preset&&!isShown&&!making;
    const made=()=>make('button',{class:'ui-link',type:'button',onclick:()=>howItsMade(r)},'How it\'s made');
    const row=make('div',{class:'result',data:{state:isShown?'shown':r.state}},make('button',{class:'row',type:'button',title:r.about,
      'aria-pressed':String(isShown),'aria-expanded':r.state==='ready'?null:String(open),onclick:()=>{
        if(r.state==='ready'){openRow='';if(!isShown)showPreset(r.preset);}
        else{openRow=openRow===r.preset?'':r.preset;renderRoom();}
      }},make('span',{},r.label),make('small',{},word)));
    if(isShown)row.append(make('div',{class:'result-more'},made()));
    else if(open){
      const need=r.state==='needs'?needsAction(r):null;
      row.append(make('div',{class:'result-more'},make('span',{class:'hint'},need?need.help:r.about+'.'),
        make('div',{class:'use-row'},need?!need.label?null:need.href?make('a',{class:'btn sm',href:need.href,target:'_blank',rel:'noopener'},need.label):make('button',{type:'button',disabled:!!b,onclick:need.act},need.label)
          :make('button',{type:'button',class:'primary',disabled:!!b,title:b?'After what is being built':'',onclick:()=>build(r)},'Build'),need?null:made())));
    }
    return row;
  }));
  $('createWorld').disabled=!embedded||!!b||!room.map;
  $('createWorld').title=embedded?'A LiftLab map from this room, to fly in':'Open Room Survey from LiftLab to create a map';
  $('fixSize').lastElementChild.textContent=room.metres?'In metres':room.size?'From the range sensor':'Not set';
  $('fixLevel').lastElementChild.textContent=!room.level?'Not level':room.level.by==='hand'?'By hand':room.level.by==='floor'?'The floor':room.level.by==='start'?'Level start':room.level.deg!=null?'±'+room.level.deg+'°':'Level';
  $('levelSay').hidden=!room.unused.start||room.level?.by==='hand';
  $('levelSay').textContent='Level start not used: '+room.unused.start+'.';
  $('fixSize').disabled=$('fixLevel').disabled=!room.map||!!b;
  sayEmpty();
}
function takeStep(room){
  const step=room.next;
  if(step.id==='map')return build(room.results[0]);
  if(step.id==='size')return setSize(true);
  if(step.id==='level')return editOrientation(true);
  if(step.id==='result')return build(step);
  return createWorld();
}
$('fixLevel').onclick=()=>editOrientation(true);
$('fixSize').onclick=()=>setSize(true);

// Something finished building in a room: show it there, and go on with what waited for it.
async function built(id,made){
  if(!inRoom()||route.id!==id||!made)return;
  const row=roomOf(id)?.results?.find(r=>r.preset===made);
  if(row?.state!=='ready'){worldAfter=null;return;}
  await refresh().catch(()=>{});
  await showPreset(made);
  if(worldAfter===id){worldAfter=null;createWorld();}
}

// Create the LiftLab map from what is shown, if it is solid; else from the surfaces, built first when they are missing.
function sayWorld(text,...actions){
  $('worldSay').hidden=!text;
  $('worldSay').replaceChildren(make('span',{class:'hint'},text),...(actions.length?[make('div',{class:'use-row'},...actions)]:[]));
}
async function createWorld(anyway=false){
  const room=roomOf(route.id),solid=()=>scene.layers.some(l=>l.solid||l.mesh?.patches?.length);
  if(!room)return;
  const surfaces=room.results.find(r=>r.next);
  if(!anyway&&!solid()&&surfaces){
    if(surfaces.state==='ready')await showPreset(surfaces.preset);
    else if(surfaces.state==='build'){worldAfter=room.id;sayWorld('Building the '+surfaces.label.toLowerCase()+' first.');build(surfaces);return;}
    else{
      sayWorld(surfaces.needs.help,...(surfaces.needs.id==='size'?[make('button',{type:'button',onclick:()=>{sayWorld('');setSize(true);}},'Set size')]:[]),
        make('button',{type:'button',onclick:()=>createWorld(true)},'Send the points only'));
      return;
    }
  }
  if(!scene.layers.length)return sayWorld('Nothing is shown to send.');
  sayWorld('Sending to LiftLab');
  const {text}=await sendWorld();
  sayWorld(text);
}
$('createWorld').onclick=()=>createWorld();

// Downloads: the room's files, then each result's own.
$('downloads').onclick=()=>{
  const room=roomOf(route.id),items=[];
  if(room?.map)items.push({label:'Map file (JSON)',href:API+'/survey.json?download=1',file:'room-survey.json'},
    {label:'Point cloud (PLY)',act:()=>saveFile(roomName(room)+'.ply',pointCloud())});
  for(const r of room?.results||[])for(const d of r.downloads||[])items.push({label:d.label,href:api(d.url),file:''});
  items.push({label:'Recording (ZIP)',href:API+'/walk.zip?'+new URLSearchParams({run:route.id}),file:route.id+'.zip'});
  toggleMenu($('downloads'),items);
};
function pointCloud(){
  const rows=model.points.map(p=>[...multiply(correction,[[p[0]],[p[1]],[p[2]]]).map(r=>+r[0].toFixed(5)),...p.slice(3,6).map(v=>Math.round(v))].join(' '));
  return ['ply','format ascii 1.0','comment '+(model.units==='m'?'metres':'relative scale')+', Z up','element vertex '+rows.length,
    ...['x','y','z'].map(k=>'property float '+k),...['red','green','blue'].map(k=>'property uchar '+k),'end_header',...rows,''].join('\n');
}
function saveFile(name,text){
  const url=URL.createObjectURL(new Blob([text])),link=make('a',{href:url,download:name.replace(/[/:]/g,'-')});
  link.click();setTimeout(()=>URL.revokeObjectURL(url),10000);
}

// One side panel: the room's, the size's, or the inspecting tools.
function sidePanel(){$('roomPanel').hidden=!$('sizePanel').hidden||!$('inspectPanel').hidden;}
function setInspect(on){
  if($('inspectPanel').hidden===!on)return;
  if(on)setSize(false);
  $('inspectPanel').hidden=!on;$('inspectOpen').setAttribute('aria-pressed',on);sidePanel();
  if(!on&&$('depthPanel').open)$('depthPanel').open=false;
  if(model){refreshTofEvidence();refreshClearance();}
  draw();
}
$('inspectOpen').onclick=()=>setInspect($('inspectPanel').hidden);
$('inspectClose').onclick=()=>setInspect(false);

// Set the size: two moments on the timeline a known distance apart.
let size={};
function setSize(on){
  if($('sizePanel').hidden===!on)return;
  if(on){
    setInspect(false);if(editingLevel)editOrientation(false,false);
    const marks=roomOf(route.id)?.marks||{},placed=new Set(model?.poses.map(p=>p.frame));   // (ends marked while recording)
    size={A:placed.has(marks.A)?marks.A:null,B:placed.has(marks.B)?marks.B:null};
    $('sizeMetres').value=marks.metres||'';
  }else size={};
  $('sizePanel').hidden=!on;sidePanel();sizeMoved();drawTimeline();
}
function sizeMoved(){
  if($('sizePanel').hidden){if(timelineMarks.length){timelineMarks=[];drawTimeline();}return;}
  const now=timeline[cursor]?.id,placed=!!model?.poses.some(p=>p.frame===now),at=id=>timeline.find(f=>f.id===id);
  timelineMarks=['A','B'].flatMap(k=>at(size[k])?[{ms:at(size[k]).ms,label:k}]:[]);
  $('sizeA').disabled=!placed||now===size.B;$('sizeB').disabled=!placed||!size.A||now===size.A;
  $('sizeAt').textContent=at(size.A)?'A at '+clock(at(size.A).ms/1000):'';$('sizeBt').textContent=at(size.B)?'B at '+clock(at(size.B).ms/1000):'';
  $('sizeMetresRow').classList.toggle('off',!size.A||!size.B);
  $('sizeSay').textContent=placed||size.A&&size.B?'':'This photo has no position: move to a mapped stretch.';
  $('sizeSet').disabled=!size.A||!size.B||!($('sizeMetres').valueAsNumber>0);
}
$('sizeA').onclick=()=>{size.A=timeline[cursor].id;sizeMoved();drawTimeline();};
$('sizeB').onclick=()=>{size.B=timeline[cursor].id;sizeMoved();drawTimeline();$('sizeMetres').focus();};
$('sizeMetres').oninput=sizeMoved;
$('sizeMetres').onkeydown=e=>{if(e.key==='Enter'&&!$('sizeSet').disabled)$('sizeSet').click();};
$('sizeCancel').onclick=()=>setSize(false);
$('sizeSet').onclick=async()=>{
  if(await act('replay-baseline',{run:route.id,A:size.A,B:size.B,metres:$('sizeMetres').valueAsNumber}))setSize(false);
};

// Setup ----------------------------------------------------------------------------------------------------------------
const setupPart=name=>$('setup-'+name);
let device=null, reconnect=false;
function openSetup(part,say=''){
  closeMenu();
  const s=state,needs=part||(!online?'server':s?.connection&&!['Live','Connecting','Disconnected'].includes(s.connection)?'camera':'');
  for(const fold of $('setup').querySelectorAll('.folds>details'))fold.open=needs?fold.id==='setup-'+needs:fold.open;
  $('setupSay').textContent=say;
  $('targetLink').href='target.html'+location.search;
  if(!$('setup').open)$('setup').showModal();
  renderSetup(s);readDevice();
  if(needs)setupPart(needs).scrollIntoView({block:'nearest'});
}
$('setupClose').onclick=()=>$('setup').close();
$('setup').onclick=e=>{if(e.target===$('setup'))$('setup').close();};
function renderSetup(s){
  const say=(part,text)=>{setupPart(part).querySelector('summary small').textContent=text;};
  say('server',serverAddress().replace('http://',''));
  say('mount',mountAngles()?mountAngles().pitch+'° down':'Not set');
  for(const part of ['camera','lens','sensors','map'])setupPart(part).hidden=!online;
  if(!s||!online)return;
  const camera=cameraState(s),connected=['Live','Connecting'].includes(s.connection);
  say('camera',camera.word);say('lens',s.calibrated?'Calibrated':'Own estimate');
  say('sensors',s.fresh?(s.tofRaw!=null?'Distance on':'Distance off')+', '+(s.motionFresh?'motion on':'motion off'):'');
  $('connect').textContent=reconnect&&connected?'Reconnect':connected?'Disconnect':'Connect';$('connect').disabled=s.recording;
  $('connectSay').textContent=s.recording?'Finish the recording to change the setup.':reconnect&&connected?'Reconnect to use the change.':camera.why||'';
  $('samples').textContent=s.samples+' of 12 views';$('sample').disabled=!s.fresh||s.recording;
  $('calibrate').disabled=s.samples<12||s.recording;$('reset').disabled=!s.samples;
  for(const field of $('setup').querySelectorAll('[data-groups] :is(input,select)'))field.disabled=s.recording;
}
$('connect').onclick=async()=>{
  const connected=['Live','Connecting'].includes(state.connection);
  if(!connected){wantCamera=true;reconnect=false;return act('connect');}
  if(!reconnect){wantCamera=false;return act('disconnect');}
  reconnect=false;if(await act('disconnect'))act('connect');
};
$('sample').onclick=()=>act('sample');$('calibrate').onclick=()=>act('calibrate');$('reset').onclick=()=>act('reset-samples');
// The device settings, by the groups the server gives them (node_params.py): each section takes its own, the rest go
// under Live map. A change is saved as it is made.
async function readDevice(){
  if(!online)return;
  try{device=await fetchJson(API+'/device-settings');}catch(e){$('setupSay').textContent=e.message;return;}
  const {params,values}=device,hosts=[...$('setup').querySelectorAll('[data-groups]')];
  const claimed=new Set(hosts.flatMap(h=>h.dataset.groups.split(',')));
  for(const host of hosts){
    const mine=params.filter(c=>host.dataset.groups==='*'?!claimed.has(c.group):host.dataset.groups.split(',').includes(c.group));
    host.className='settings-grid';
    host.replaceChildren(...mine.map(c=>settingRow(c,values,controlInput(c,values[c.key],async v=>{
      values[c.key]=c.kind==='choice'&&typeof c.default==='number'?Number(v):v;
      const saved=await act('device-settings',{values});
      $('setupSay').textContent=saved?'Saved':$('error').firstElementChild.textContent;
      if(saved&&['Live','Connecting'].includes(state.connection)&&c.group!=='Live map')reconnect=true;
      renderSetup(state);
    }))));
  }
  const spec=params.find(p=>p.key==='tof_address');
  if(!$('address').options.length){$('address').replaceChildren(...spec.options.map(([v,t])=>new Option(t,v)));$('address').value=values.tof_address;}
  renderSetup(state);
}
// The camera's angles on the drone, kept in this browser.
for(const id of ['mountPitch','mountRoll']){
  const kept=localStorage.getItem('room-survey-'+id);
  if(kept!==null)$(id).value=kept;
  $(id).onchange=()=>{if($(id).reportValidity()){localStorage.setItem('room-survey-'+id,$(id).value);renderSetup(state);}};
}
function mountAngles(){
  const pitch=$('mountPitch').valueAsNumber,roll=$('mountRoll').valueAsNumber;
  return Number.isFinite(pitch)&&Number.isFinite(roll)?{pitch,roll}:null;
}
// Which survey server this page talks to. A page the server hands out itself always talks to that one.
$('serverTab').onclick=()=>{$('serverTab').href=location.href;};
$('serverAddress').value=serverAddress();$('serverAddress').disabled=!API;
$('serverSay').textContent=API?'On this computer only, like http://127.0.0.1:8779.':'This page comes from the survey server itself.';
$('serverAddress').onchange=()=>{
  const base=companionOrigin($('serverAddress').value.trim());
  if(!base){$('serverSay').textContent='The server runs on this computer: http://127.0.0.1:PORT or http://localhost:PORT.';return;}
  try{localStorage.setItem(ADDRESS_KEY,base);}catch{}
  const next=new URL(location.href);next.searchParams.set('companion',base);location.replace(next);
};

updateViewControls();
poll();
