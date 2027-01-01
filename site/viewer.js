// Rebuild three.js with the command in the repository README.
import { Scene, Color, PerspectiveCamera, ACESFilmicToneMapping, WebGLRenderer, HemisphereLight, DirectionalLight,
  PMREMGenerator, Vector3, Box3, AnimationMixer, GridHelper, Mesh, PlaneGeometry, ShadowMaterial, PCFSoftShadowMap, Group,
  OrbitControls, GLTFLoader, RoomEnvironment } from './three.js?v=7';

// Each asset is a rigid hierarchy. Keep the torso near the origin when the
// animation includes travel, but let the deck move to show foot contact.
export async function mount(stage, file, status) {
  const canvas = stage.querySelector('canvas');
  const renderer = new WebGLRenderer({canvas, antialias:true});
  renderer.toneMapping = ACESFilmicToneMapping;
  renderer.toneMappingExposure = .79;
  const quality=stage.querySelector('.quality');
  const kit=stage.querySelector('.kit');
  renderer.shadowMap.type=PCFSoftShadowMap;
  const scene = new Scene();
  scene.background = new Color(0x151e29);
  const camera = new PerspectiveCamera(32, 1, .05, 600);
  const controls = new OrbitControls(camera, canvas);
  controls.zoomToCursor = true;
  controls.enablePan = false;
  const gltf = await new GLTFLoader().loadAsync(file, e=>{
    // A compressed HTTP response can be smaller than the decoded stream.
    // Only count decoded bytes, independent of the transfer encoding.
    status.textContent = 'GLB · '+(e.loaded/1048576).toFixed(1)+' MiB';
  });
  const rig = gltf.scene, root = rig.children[0];
  const deck = new Group();
  scene.add(deck);
  deck.add(rig);
  const bounds = new Box3().setFromObject(rig, true);
  const center = bounds.getCenter(new Vector3());
  const height = bounds.max.y - bounds.min.y;
  const start = root.position.clone();
  // Use a square spacing so the grid can wrap without a visible seam.
  const tile = height / 6;
  const grid = new GridHelper(tile*96,96,0x354455,0x354455);
  grid.position.y = bounds.min.y - .01;
  grid.material.transparent = true;
  grid.material.opacity = .55;
  scene.add(grid);
  // A floor catcher receives the actual animated silhouette. Keep the
  // shadow frustum in deck space as root travel is cancelled below.
  const floor = new Mesh(new PlaneGeometry(height*6,height*6),
                         new ShadowMaterial({opacity:.52,depthWrite:false}));
  floor.rotation.x=-Math.PI/2;
  floor.position.y=bounds.min.y;
  floor.receiveShadow=true;
  scene.add(floor);
  const equipment=[];
  rig.traverse(node=>{
    if (!node.isMesh) return;
    node.castShadow=true;
    if (/^(Kit_)?(Shield|Rifle)/.test(node.name)) equipment.push(node);
  });
  kit.hidden=!equipment.length;
  let key;
  const env = new RoomEnvironment();
  const generator = new PMREMGenerator(renderer);
  const texture = generator.fromScene(env,.04);
  scene.environment = texture.texture;
  scene.environmentIntensity = .42;
  generator.dispose();
  env.dispose();
  scene.add(new HemisphereLight(0xf2f7ff,0xdfe2ff,.48));
  for (const [x,y,z,power,color] of [[-5,8,5,2,0xffefd7],[4,6,-5,3,0xa2cbff]]) {
    const light = new DirectionalLight(color,power);
    light.position.set(x,y,z);
    if (!key) {
      key=light;
      key.castShadow=true;
      key.position.multiplyScalar(height);
      const span=height*1.04;
      Object.assign(key.shadow.camera,{left:-span,right:span,top:span,bottom:-span,near:.05,far:height*20});
      key.shadow.camera.updateProjectionMatrix();
      key.shadow.normalBias=.001*height;
      key.shadow.bias=-.00008;
    }
    scene.add(light);
  }
  const mixer = new AnimationMixer(rig);
  const clips = gltf.animations;
  const select = stage.querySelector('select');
  const time = stage.querySelector('input');
  const clock = stage.querySelector('output');
  const pause = stage.querySelector('.pause');
  let current, position=0, playing=false, frame, previous=0;
  controls.target.copy(center);
  controls.minDistance = height*.45;
  controls.maxDistance = height*6;
  function reset() {
    const distance = height*2.18/Math.min(1,camera.aspect*1.2);
    camera.position.copy(center).addScaledVector(new Vector3(-.38,.075,1).normalize(),distance);
    controls.update();
  }
  // Limit the backing store on high-DPI and particularly large displays.
  function outputSize() {
    const level=Number(quality.value);
    const area=Math.max(1,canvas.clientWidth*canvas.clientHeight);
    const ratio=[0,1,Math.min(2,Math.max(1.5,devicePixelRatio)),3][level];
    renderer.setPixelRatio(Math.min(ratio,Math.sqrt(5500000/area)));
    renderer.setSize(canvas.clientWidth,canvas.clientHeight,false);
  }
  function setQuality() {
    const level=Number(quality.value);
    renderer.shadowMap.enabled=level>1;
    floor.visible=level>1;
    const resolution=level===3?2048:1024;
    if (key.shadow.mapSize.x!==resolution) {
      key.shadow.map?.dispose();
      key.shadow.map=null;
      key.shadow.mapSize.setScalar(resolution);
    }
    outputSize();
    if (current) draw();
  }
  quality.onchange=setQuality;
  kit.onclick=()=>{
    const enabled=kit.getAttribute('aria-pressed')!=='true';
    kit.setAttribute('aria-pressed',String(enabled));
    for (const mesh of equipment) mesh.visible=enabled;
    draw();
  };
  function resize() {
    if (!canvas.clientWidth || !canvas.clientHeight) return;
    camera.aspect = canvas.clientWidth / canvas.clientHeight;
    camera.updateProjectionMatrix();
    outputSize();
    reset();
  }
  function draw() {
    current.time = position;
    mixer.update(0);
    deck.position.set(start.x-root.position.x,0,start.z-root.position.z);
    grid.position.x = deck.position.x % tile;
    grid.position.z = deck.position.z % tile;
    renderer.render(scene,camera);
    time.value = position;
    clock.textContent = position.toFixed(1)+' / '+time.max+' s';
  }
  function tick(now) {
    if (!playing || !stage.open) return;
    if (previous) position = (position+Math.min(.1,(now-previous)/1000))%Number(time.max);
    previous=now;
    draw();
    frame=requestAnimationFrame(tick);
  }
  function play(value) {
    playing=value;
    cancelAnimationFrame(frame);
    previous=0;
    pause.textContent=value?'Ⅱ':'▶';
    pause.setAttribute('aria-label',value?'Pause':'Play');
    if (playing) frame=requestAnimationFrame(tick);
  }
  function choose() {
    mixer.stopAllAction();
    const clip = clips[select.selectedIndex];
    current = mixer.clipAction(clip).reset().play();
    time.max = clip.duration;
    position=0;
    draw();
  }
  select.replaceChildren(...clips.map(c=>new Option(c.name,c.name)));
  select.onchange = choose;
  pause.onclick=()=>play(!playing);
  time.oninput=()=>{play(false);position=Number(time.value);draw();};
  stage.querySelector('.reset').onclick=reset;
  controls.addEventListener('change',()=>{ if(current && !playing) draw(); });
  new ResizeObserver(resize).observe(canvas);
  stage.addEventListener('close',()=>play(false));
  setQuality();
  resize();
  choose();
  stage.querySelector('fieldset').disabled=false;
  status.hidden=true;
  return ()=>{resize();draw();play(!matchMedia('(prefers-reduced-motion: reduce)').matches);};
}
