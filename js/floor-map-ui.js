'use strict';
const floorMappingUI = (() => {
  const get = id => document.getElementById('floor'+id);
  const newSession=()=>Array.from(crypto.getRandomValues(new Uint32Array(4)),v=>v.toString(16)).join('-');
  let state;
  function view(sim) {
    for (const [id,on] of [['navCamera',!sim],['navSim',sim]]) {
      document.getElementById(id).setAttribute('aria-pressed',String(on));
      document.getElementById(id+'Pane').hidden=!on;
    }
  }
  document.getElementById('navCamera').onclick=()=>view(false);
  document.getElementById('navSim').onclick=()=>view(true);
  function render() {
    const s=state;
    if (!s) return;
    const pi=s.host==='pi';
    get('Host').textContent=s.where;
    get('Where').disabled=!!(s.running || s.pending || s.busy);
    get('Connect').hidden=pi;
    document.getElementById('setupMac').hidden=pi;
    document.getElementById('setupPi').hidden=!pi;
    get('Status').textContent=s.status;
    get('Stats').textContent=s.stats || '';
    const img=get('Image');
    img.hidden=!s.image;
    if (s.image && img.src!==s.image) img.src=s.image;
    get('Pause').disabled=!s.started || s.done || s.busy;
    get('Pause').textContent=s.running?'Pause':'Resume';
    get('Start').disabled=s.running || s.busy || s.pending;
    get('Save').disabled=!s.stats || s.busy || s.pending;
    for (const id of ['Walk','Map','Refresh','Level']) get(id).disabled=s.running || s.busy || s.pending;
  }
  function options(id,first,items,value) {
    const select=get(id);
    select.replaceChildren(new Option(first,''),...items.map(v=>new Option(v,v)));
    select.value=items.includes(value)?value:'';
  }
  function sources() {
    get('Level').checked=state.level!==false;
    options('Walk','Live downward camera',state.walks,state.walk);
    options('Map','Build a new map',state.maps,state.map);
  }
  function pause(s) {
    s.running=false;
    clearTimeout(s.timer);
  }
  // The computer that makes it: where the design has that job (jobs.js; Computers → Architecture)
  const place=()=>{const at=typeof jobAt==='function'?jobAt('place'):'ground';return {host:at&&at!=='ground'?'pi':'mac',where:at?spotName(at):''};};
  function select(d) {
    if (state?.running) { pause(state); state.status='Paused when selection changed.'; }
    state=null;
    if (!d) return;
    const {host,where}=place();
    d.visualSessions ||= {};
    state=d.visualSessions[host] ||= {host,session:newSession(),walks:[],maps:[],status:'Refresh sources to check this computer.'};
    state.where=where;
    sources();render();
  }
  get('Where').onclick=()=>archOpen({kind:'job',id:'place'});
  // the design's computers changed: another one makes it now, or it has another name
  function placed() { if (!state || !fleet.selected) return; const {host,where}=place(); if (host!==state.host) select(fleet.selected); else if (where!==state.where) { state.where=where; render(); } }
  async function request(s,op,extra={}) {
    const base=op==='list'||op==='start'?(s.host==='pi'?'http://127.0.0.1:8780':window.surveyCompanionOrigin()):s.base;
    if (!base) throw Error('Set the local server address in Room Survey.');
    if (op==='start') s.base=base;
    const r=await fetch(base+'/floor-map',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({op,session:s.session,...extra}),signal:AbortSignal.timeout(15000)});
    const data=await r.json();
    if (!r.ok || data.error) throw Error(data.error || 'Room Survey request failed.');
    if ((data.host==='pi')!==(s.host==='pi')) throw Error('Wrong navigation service. Check Setup.');
    return data;
  }
  function failed(s,e) {
    pause(s);
    s.status=e instanceof TypeError || e instanceof SyntaxError ?
      (s.host==='pi'?'Check the Pi service and SSH tunnel in Setup.':'Start the updated Room Survey server and check its address.') : e.message;
  }
  async function step(s) {
    if (!s.running || s.pending) return;
    s.pending=true;render();
    try {
      const r=await request(s,'step');
      if (!r.unchanged) s.status=[r.progress,r.status].filter(Boolean).join(' · ');
      if (r.done) { pause(s);s.done=true; }
      if (r.image) {
        s.image='data:image/jpeg;base64,'+r.image;
        s.stats=r.mapped+' mapped · '+(r.assumed_level?'assumed level':'measured attitude')+' · last match X '+r.xy[0].toFixed(2)+' m · Y '+r.xy[1].toFixed(2)+' m · height '+r.height.toFixed(2)+' m · '+
          r.inliers+' inliers · '+r.landmarks+' landmark views · '+r.corrections+' anchor updates · last adjustment '+
          (100*r.correction).toFixed(1)+' cm · '+(r.calibrated?'calibrated lens':'approximate lens, check scale');
      }
    } catch(e) { failed(s,e); }
    finally {
      s.pending=false;
      if (s===state) render();
      if (s.running) s.timer=setTimeout(()=>step(s),s.replay?15:240);
    }
  }
  async function action(op) {
    const s=state;
    if (!s || s.busy || s.pending) return;
    s.busy=true;render();
    try {
      if (op==='start') {
        if (s.image && !s.saved && !confirm('Replace this unsaved floor map?')) return;
        const walk=get('Walk').value,map=get('Map').value;
        s.session=newSession();
        const r=await request(s,op,{walk,map,level:get('Level').checked});
        Object.assign(s,{walk,map,replay:!!walk,started:true,done:false,running:s===state,image:r.image?'data:image/jpeg;base64,'+r.image:null,stats:'',saved:false,status:r.status});
        if (s.running) step(s);
      } else if (op==='list') {
        Object.assign(s,await request(s,op));
        s.status=(s.host==='pi'?'Pi':'Ground station')+' connected.';
        if (s===state) sources();
      } else {
        const r=await request(s,op);
        s.saved=true;
        s.status='Saved in '+(s.host==='pi'?'~/liftlab-navigation/':'Room Survey / ')+'floor-maps/'+r.name;
        s.maps.unshift(r.name);
        if (s===state) sources();
      }
    } catch(e) { failed(s,e); }
    finally { s.busy=false;if (s===state) render(); }
  }
  get('Connect').onclick=()=>openRoomSurvey({setup:'camera'});
  get('Refresh').onclick=()=>action('list');
  get('Start').onclick=()=>action('start');
  get('Save').onclick=()=>{pause(state);action('save');};
  get('Pause').onclick=()=>{
    if (state.running) { pause(state);state.status='Paused.'; }
    else { state.running=true;state.saved=false;step(state); }
    render();
  };
  get('Level').onchange=e=>{state.level=e.target.checked;};
  get('Walk').onchange=e=>{state.walk=e.target.value;};
  get('Map').onchange=e=>{state.map=e.target.value;};
  return {select,placed};
})();
