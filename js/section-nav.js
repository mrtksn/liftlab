'use strict';
// One navigation bar per panel, outside the panes: it survives tab and device rerenders, and tabs moving between
// panels (dock.js), which keeps it under the panel's tab strip.
function initSectionNavigation(root){
  if(root.dataset.sectionNav)return;root.dataset.sectionNav='1';
  const tabs=root.querySelector(':scope > .tabs'),panes=()=>[...root.querySelectorAll(':scope > [role="tabpanel"]')];
  const nav=el('nav',{class:'section-nav','aria-label':'Sections in this tab'}),menu=UI.details({class:'section-jump',title:''}),summary=menu.querySelector('summary'),links=el('div',{class:'section-links ui-pop'}),current=el('span',{class:'section-current'}),previous=el('a',{class:'section-neighbor section-previous'}),next=el('a',{class:'section-neighbor section-next'});
  summary.append(current);menu.append(links);nav.append(previous,menu,next);tabs.after(nav);
  let sections=[],activePane=null,activeIndex=0,frame=0,nextId=0,refreshNeeded=true;
  const headingSelector='.sec > h2, .hw-group > h3, .ai-view h2, .ai-view h3';
  const title=h=>{if(h.dataset.name)return h.dataset.name;const copy=h.cloneNode(true);copy.querySelectorAll('small,button,.srcs,.src-tag').forEach(n=>n.remove());return copy.textContent.trim();};
  // What stays in sight under the bar in a pane: its tools and its pinned cards (always on top, so not listed)
  const stuck=pane=>[...(pane?.querySelectorAll(':scope > :is(#computerToolsSec,.gs-pinned,.card-pinned)')||[])].reduce((h,n)=>h+(n.offsetParent?n.offsetHeight:0),0);
  const schedule=(refresh=false)=>{refreshNeeded||=refresh;if(!frame)frame=requestAnimationFrame(update);};
  const pageScrolling=()=>getComputedStyle(root).overflowY==='visible';
  // Where the tab strip sticks: the panel's top, or lower on a page that keeps the 3D view in sight (the Map editor's)
  const stickTop=()=>parseFloat(getComputedStyle(tabs).top)||0;
  const jump=s=>{
    if(!s)return;menu.open=false;
    s.heading.querySelector(':scope > [aria-expanded="false"]')?.click();   // (a closed group opens)
    const page=pageScrolling(),top=(page?0:root.getBoundingClientRect().top+root.clientTop)+stickTop()+tabs.offsetHeight+nav.offsetHeight+stuck(activePane);
    (page?window:root).scrollTo({top:(page?window.scrollY:root.scrollTop)+s.heading.getBoundingClientRect().top-top-10,behavior:matchMedia('(prefers-reduced-motion: reduce)').matches?'auto':'smooth'});
    s.heading.tabIndex=-1;s.heading.focus({preventScroll:true});schedule();
  };
  previous.addEventListener('click',e=>{e.preventDefault();jump(sections[activeIndex-1]);});
  next.addEventListener('click',e=>{e.preventDefault();jump(sections[activeIndex+1]);});
  function update(){
    frame=0;const pane=panes().find(p=>!p.hidden);if(!pane)return;
    if(refreshNeeded||pane!==activePane){
      refreshNeeded=false;activePane=pane;
      const heads=[...pane.querySelectorAll(headingSelector)].filter(h=>h.getClientRects().length&&!h.closest('.card-pinned,.card-over'));
      const changed=heads.length!==sections.length||heads.some((h,i)=>h!==sections[i]?.heading||title(h)!==sections[i]?.name);
      if(changed){
        sections=heads.map(h=>{if(!h.id)h.id=root.id+'-section-anchor-'+nextId++;return {heading:h,name:title(h)};});links.textContent='';
        sections.forEach(s=>{s.link=el('a',{href:'#'+s.heading.id,text:s.name,class:s.heading.tagName==='H3'?'section-sub':''});s.link.addEventListener('click',e=>{
          e.preventDefault();jump(s);
        });links.append(s.link);});
      }
    }
    nav.hidden=sections.length<2;if(nav.hidden)return;
    root.style.setProperty('--section-tabs-height',stickTop()+tabs.offsetHeight+'px');root.style.setProperty('--section-nav-height',nav.offsetHeight+'px');
    const top=nav.getBoundingClientRect().bottom+stuck(pane)+16;let index=0;
    sections.forEach((s,i)=>{if(s.heading.getBoundingClientRect().top<=top)index=i;});
    if(pageScrolling()?root.getBoundingClientRect().top<0&&root.getBoundingClientRect().bottom<=window.innerHeight+3:root.scrollTop>0&&root.scrollHeight-root.scrollTop-root.clientHeight<3)index=sections.length-1;
    activeIndex=index;current.textContent=sections[index].name;
    summary.title=sections[index].name+' · Show all sections';
    summary.setAttribute('aria-label',sections[index].name+' · Show all sections');
    for(const [a,s,dir] of [[previous,sections[index-1],'previous'],[next,sections[index+1],'next']]){
      a.style.visibility=s?'visible':'hidden';a.tabIndex=s?0:-1;
      if(s){a.href='#'+s.heading.id;a.textContent=dir==='previous'?'‹ '+s.name:s.name+' ›';a.title=s.name;a.setAttribute('aria-label',(dir==='previous'?'Previous':'Next')+' section: '+s.name);}
      else {a.removeAttribute('href');a.textContent='';a.removeAttribute('aria-label');a.removeAttribute('title');}
    }
    sections.forEach((s,i)=>{if(i===index)s.link.setAttribute('aria-current','location');else s.link.removeAttribute('aria-current');});
  }
  root.addEventListener('scroll',()=>schedule(),{passive:true});menu.addEventListener('toggle',()=>schedule());
  window.addEventListener('scroll',()=>{if(pageScrolling())schedule();},{passive:true});
  menu.addEventListener('keydown',e=>{if(e.key==='Escape'){menu.open=false;summary.focus();}});
  new ResizeObserver(()=>schedule(true)).observe(root);new ResizeObserver(()=>schedule()).observe(tabs);
  const hasHeading=n=>n.nodeType===1&&(n.matches(headingSelector)||n.querySelector(headingSelector));
  const observer=new MutationObserver(records=>{
    for(const r of records){
      if(nav.contains(r.target))continue;
      if(r.type==='attributes'&&r.oldValue!==r.target.getAttribute(r.attributeName)){schedule(true);break;}
      if(r.type==='childList'&&(r.target.matches(headingSelector)||[...r.addedNodes,...r.removedNodes].some(hasHeading))){schedule(true);break;}
    }
  });observer.observe(root,{subtree:true,childList:true,attributes:true,attributeOldValue:true,attributeFilter:['hidden','open']});
  document.addEventListener('cardpins',()=>schedule(true));document.addEventListener('docklayout',()=>schedule(true));document.addEventListener('robotkind',()=>schedule(true));
  schedule(true);
}
UI_PANELS.elements(true).forEach(initSectionNavigation);
document.addEventListener('dockpanel',e=>initSectionNavigation(e.detail));   // (a panel made later)
