const $ = selector=>document.querySelector(selector);
const language=$('#language');
function translate(zh) {
  document.documentElement.lang=zh?'zh-Hant':'en';
  for (const node of document.querySelectorAll('[data-zh]')) {
    node.dataset.en ??= node.textContent;
    node.textContent=zh?node.dataset.zh:node.dataset.en;
  }
  language.textContent=zh?'EN':'繁中';
}
translate(navigator.language.startsWith('zh'));
language.onclick=()=>translate(document.documentElement.lang==='en');

const media=$('#media'), movie=$('video'), viewer=$('#viewer');
for(const dialog of [media,viewer]) {
  dialog.querySelector('.close').onclick=()=>dialog.close();
  dialog.onclick=e=>{if (e.target===dialog) dialog.close();};
}
for(const trigger of document.querySelectorAll('[data-film]')) {
  trigger.onclick=()=>{
    movie.src=trigger.dataset.film;
    media.showModal();
    movie.play().catch(()=>{ /* Native controls remain available. */ });
  };
}
media.onclose=()=>{movie.pause();movie.removeAttribute('src');movie.load();};

let load;
$('#orbit').onclick=async()=>{
  viewer.showModal();
  const status=$('#loading');
  try {
    load ??= import('./viewer.js?v=7').then(lib=>lib.mount(viewer,$('#download').href,status));
    const resume=await load;
    if (viewer.open) resume();
  } catch(e) {
    status.textContent=document.documentElement.lang==='en'?
      '3D unavailable. Try the film or download the GLB.':'無法啟動 3D 檢視器。請改看影片或下載 GLB。';
    console.error(e);
  }
};

const views=[...document.querySelectorAll('[data-shot]')];
const still=$('#still');
function choose(i) {
  const target=views[i];
  still.src=target.dataset.shot;
  still.alt=target.dataset.alt;
  $('#original').href=still.src;
  $('#counter').textContent='0'+(i+1)+' / 0'+views.length;
  views.forEach(node=>node.setAttribute('aria-pressed',String(node===target)));
}
views.forEach((node,i)=>{
  node.onclick=()=>choose(i);
  node.onkeydown=e=>{
    const step={ArrowLeft:-1,ArrowUp:-1,ArrowRight:1,ArrowDown:1}[e.key];
    if (!step) return;
    e.preventDefault();
    const next=(i+step+views.length)%views.length;
    views[next].focus();
    choose(next);
  };
});
const slider=$('#split');
if (slider) slider.oninput=()=>$('#panel').style.setProperty('--split',slider.value+'%');
