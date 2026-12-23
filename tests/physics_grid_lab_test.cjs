const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict'),path=require('node:path');
const html=fs.readFileSync(path.join(__dirname,'..','index.html'),'utf8');
const code=id=>html.match(new RegExp('<script id="'+id+'">([\\s\\S]*?)<\\/script>'))[1];
const core=code("physics-core");
const {Vector3,Body,PhysicsWorld,CircularMotion,ForceEquilibrium,IdealGas,GasProcess,CarnotCycle,GAS_R,processFromEndpoints}=vm.runInNewContext(core+'\n;({Vector3,Body,PhysicsWorld,CircularMotion,ForceEquilibrium,IdealGas,GasProcess,CarnotCycle,GAS_R,processFromEndpoints})');
const v=(x=0,y=0,z=0)=>new Vector3(x,y,z), near=(a,b,t=1e-8)=>assert.ok(Math.abs(a-b)<t,a+' != '+b);
const B=(name,p,velocity,m=1,g=0,r=.45,force=v())=>new Body({id:name,name,mass:m,radius:r,position:p,velocity,gravity:g,force});
const steps=(w,n)=>{for(let i=0;i<n;i++)w.step();};
const pair=()=>[B('A',v(-3,1,0),v(3,0,0)),B('B',v(3,1,0),v(-1,0,0),2)];
let tests=0;function test(n,f){f();tests++;console.log('PASS',n);}
test('Stage 1 free fall + energy conservation',()=>{let b=B('A',v(0,10,0),v(),2,9.81),w=new PhysicsWorld([b]);steps(w,120);near(b.position.y,5.095);near(b.velocity.y,-9.81);near(w.mechanical(),196.2);});
test('Stage 1 arbitrary 3D force',()=>{let b=B('A',v(),v(),2,0,.45,v(4,6,8)),w=new PhysicsWorld([b]);steps(w,120);near(b.position.sub(v(1,1.5,2)).length(),0);});
test('Elastic unequal masses: A=-7/3, B=5/3, momentum and kinetic energy conserved',()=>{let w=new PhysicsWorld(pair(),{restitution:1});const p=w.momentum(),k=w.kinetic();steps(w,240);assert.equal(w.collisionCount,1);near(w.bodies[0].velocity.x,-7/3);near(w.bodies[1].velocity.x,5/3);near(w.momentum().sub(p).length(),0);near(w.kinetic(),k);near(w.lastEvent.impulse,16/3);});
test('Partially inelastic: restitution 0.5, energy loss 4 J, momentum conserved',()=>{let w=new PhysicsWorld(pair(),{restitution:.5});const p=w.momentum(),k=w.kinetic();steps(w,240);near(w.momentum().sub(p).length(),0);near(k-w.kinetic(),4);near(w.bodies[1].velocity.x-w.bodies[0].velocity.x,2);});
test('Zero restitution, no merge: common normal velocity',()=>{let w=new PhysicsWorld(pair(),{restitution:0});steps(w,240);assert.equal(w.bodies.length,2);near(w.bodies[0].velocity.x,1/3);near(w.bodies[1].velocity.x,1/3);});
test('Perfectly inelastic merge: mass 3, velocity 1/3, momentum conserved',()=>{let w=new PhysicsWorld(pair(),{stick:true,restitution:0});steps(w,240);assert.equal(w.bodies.length,1);near(w.bodies[0].mass,3);near(w.bodies[0].velocity.x,1/3);near(w.lastEvent.loss,16/3);near(w.lastEvent.after.sub(w.lastEvent.before).length(),0);});
test('Oblique 3D collision: vector momentum and kinetic energy conserved',()=>{let w=new PhysicsWorld([B('A',v(-3,1,0),v(3,0,.3)),B('B',v(2,1.25,.75),v(-.8,0,-.1),1.5)],{restitution:1});const p=w.momentum(),k=w.kinetic();steps(w,240);assert.equal(w.collisionCount,1);near(w.momentum().sub(p).length(),0);near(w.kinetic(),k);});
test('Ground bounce: restitution, no below-floor penetration',()=>{let b=B('A',v(0,.5,0),v(2,-3,0)),w=new PhysicsWorld([b],{floor:true,restitution:.7});steps(w,5);assert.equal(w.floorCount,1);near(b.velocity.y,2.1);near(b.velocity.x,2);assert(b.position.y>=b.radius);near(w.lastEvent.impulse,5.1);});
test('Resting body on floor does not sink',()=>{let b=B('A',v(0,.45,0),v(),1,9.81),w=new PhysicsWorld([b],{floor:true,restitution:.7});steps(w,1200);near(b.position.y,.45);near(b.velocity.y,0);assert.equal(w.floorCount,0);});
test('Fast head-on collision detected by adaptive substeps',()=>{let w=new PhysicsWorld([B('A',v(-.4,1,0),v(30,0,0),1,0,.15),B('B',v(.4,1,0),v(-30,0,0),1,0,.15)]);steps(w,3);assert.equal(w.collisionCount,1);near(w.bodies[0].velocity.x,-30);});
test('Separating objects do not receive false collision impulse',()=>{let w=new PhysicsWorld([B('A',v(-.44,1,0),v(-.1,0,0)),B('B',v(.44,1,0),v(.1,0,0))]);steps(w,1);assert.equal(w.collisionCount,0);assert(w.bodies[0].position.sub(w.bodies[1].position).length()>=.9-1e-9);});
test('Three-body chain: energy and momentum conserved',()=>{let w=new PhysicsWorld([B('A',v(-3,1,0),v(4,0,0)),B('B',v(0,1,0),v()),B('C',v(2,1,0),v())]);const p=w.momentum(),k=w.kinetic();steps(w,240);assert(w.collisionCount>=2);near(w.momentum().sub(p).length(),0);near(w.kinetic(),k);});
test('External work: ΔK equals F·Δx',()=>{const b=B('A',v(),v(),2,0,.45,v(4,0,0)),w=new PhysicsWorld([b]);steps(w,120);near(b.position.x,1);near(w.externalWork,4);near(w.kinetic(),4);near(w.energyResidual(),0);});
test('Static friction: 3N applied is balanced by 3N friction',()=>{const b=B('A',v(0,.45,0),v(),1,9.81,.45,v(3,0,0)),w=new PhysicsWorld([b],{floor:true,muS:.5,muK:.3});steps(w,120);near(b.position.x,0);near(b.velocity.x,0);near(b.frictionForce.x,-3);near(w.frictionLoss,0);near(w.energyResidual(),0);});
test('Kinetic friction: v=5 m/s, stopping distance v²/(2μg)',()=>{const b=B('A',v(0,.45,0),v(5,0,0),1,9.81),w=new PhysicsWorld([b],{floor:true,muS:.45,muK:.3});steps(w,360);near(b.position.x,25/(2*.3*9.81),1e-7);near(b.velocity.x,0);near(w.frictionLoss,12.5,1e-7);near(w.energyResidual(),0,1e-7);});
test('Applied force above static threshold: net force 6-2.943N',()=>{const b=B('A',v(0,.45,0),v(),1,9.81,.45,v(6,0,0)),w=new PhysicsWorld([b],{floor:true,muS:.5,muK:.3});steps(w,120);near(b.velocity.x,3.057);near(b.position.x,1.5285);near(w.energyResidual(),0);});
test('Static friction includes vertical applied force in normal reaction',()=>{const b=B('A',v(0,.45,0),v(),1,9.81,.45,v(4,3,0)),w=new PhysicsWorld([b],{floor:true,muS:.5,muK:.3});steps(w,120);near(b.velocity.x,4-.3*6.81);});
test('Spring quarter-period and energy conservation (Verlet)',()=>{const b=B('A',v(1.5,1,0),v(),1,0),w=new PhysicsWorld([b],{spring:{k:12,x0:0}});near(b.springForce().x,-18);near(w.springEnergy(),13.5);const n=Math.round(Math.PI/2/Math.sqrt(12)*120);steps(w,n);assert(Math.abs(b.position.x)<.03);assert(Math.abs(w.kinetic()-13.5)<.01);assert(Math.abs(w.energyResidual())<.01);steps(w,2400);assert(Math.abs(w.energyResidual())<.01);});
test('Inelastic collision loss is counted independently from friction',()=>{let w=new PhysicsWorld(pair(),{restitution:.5});steps(w,240);near(w.collisionLoss,4);near(w.frictionLoss,0);near(w.energyResidual(),0);});
test('Floor impact splitting preserves ballistic energy balance',()=>{const b=B('A',v(0,5,0),v(2,0,0),1,9.81),w=new PhysicsWorld([b],{floor:true,restitution:.7});steps(w,360);assert(w.floorCount>0);near(w.energyResidual(),0,1e-6);});
test('Invalid Coulomb coefficients rejected',()=>assert.throws(()=>new PhysicsWorld([B('A',v(),v())],{muS:.1,muK:.2})));
test('Spring restrictions reject unsupported multi-body spring',()=>assert.throws(()=>new PhysicsWorld(pair(),{spring:{k:12,x0:0}})));
test('Uniform circular motion: radius, speed, centripetal force, zero power',()=>{const c=new CircularMotion({mass:2,radius:3,speed:4});for(const t of [0,.1,1,10,100]){const q=c.at(t);near(q.p.length(),3);near(q.v.length(),4);near(q.a.length(),16/3);near(q.f.length(),32/3);near(q.p.dot(q.v),0,1e-7);near(q.f.dot(q.v),0,1e-7);near(q.kinetic,16);}});
test('Circular period closure and direction reversal',()=>{const c=new CircularMotion({mass:1,radius:2,speed:-3,angle:.2}),q=c.at(0);near(c.at(c.period).p.sub(q.p).length(),0);assert(c.omega<0);near(c.period,4*Math.PI/3);});
test('Zero speed has no circular period or centripetal force',()=>{const c=new CircularMotion({mass:1,radius:2,speed:0});assert.equal(c.period,Infinity);near(c.at(5).force,0);});
test('Circular finite difference velocity and acceleration',()=>{const c=new CircularMotion({mass:3,radius:4,speed:6,angle:.3}),t=1,h=1e-5,q=c.at(t),a=c.at(t-h),b=c.at(t+h);near(b.p.sub(a.p).scale(1/(2*h)).sub(q.v).length(),0,1e-6);near(b.v.sub(a.v).scale(1/(2*h)).sub(q.a).length(),0,1e-6);});
test('Force equilibrium vector components with gravity',()=>{const f=new ForceEquilibrium({mass:2,gravity:9.81,forces:[{name:'A',mag:19.62,angle:Math.PI/2},{name:'B',mag:10,angle:0},{name:'C',mag:10,angle:Math.PI}]});assert(f.balanced());near(f.resultant().length(),0);near(f.acceleration().length(),0);});
test('Net force and Newton second law; required balancing force',()=>{const f=new ForceEquilibrium({mass:2,gravity:9.81,forces:[{name:'A',mag:0,angle:0},{name:'B',mag:6,angle:0},{name:'C',mag:8,angle:Math.PI/2}]});near(f.resultant().x,6);near(f.resultant().y,-11.62);near(f.acceleration().x,3);const q=f.requiredForce(0);near(q.x,-6);near(q.y,11.62);});
test('Invalid circular radius rejected',()=>assert.throws(()=>new CircularMotion({mass:1,radius:0,speed:2})));
test('Ideal gas: PV=nRT, internal energy and gamma',()=>{const g=new IdealGas(1),a=g.state(300,.024);near(a.P*a.V,GAS_R*300);near(a.U,1.5*GAS_R*300);near(g.gamma,5/3);});
test('Isothermal expansion and compression: Q=W, ΔU=0, entropy sign',()=>{const gas=new IdealGas(1),a=new GasProcess({gas,T:300,V:.024,type:'isothermal',ratio:2}).at(1),b=new GasProcess({gas,T:300,V:.048,type:'isothermal',ratio:.5}).at(1);near(a.W,300*GAS_R*Math.log(2));near(a.Q,a.W);near(a.dU,0);near(a.dS,GAS_R*Math.log(2));near(a.Q+b.Q,0);});
test('Adiabatic expansion: PV^gamma constant, Q=0, ΔS=0',()=>{const gas=new IdealGas(1),p=new GasProcess({gas,T:300,V:.024,type:'adiabatic',ratio:2}),a=p.at(0),b=p.at(1);near(b.T,300*2**(-2/3));near(b.Q,0);near(b.dS,0);near(a.P*a.V**gas.gamma,b.P*b.V**gas.gamma);near(b.W,-b.dU);});
test('Isobaric process: P constant, W=PΔV, heat nCpΔT',()=>{const gas=new IdealGas(.5),p=new GasProcess({gas,T:300,V:.024,type:'isobaric',ratio:1.5}),a=p.at(0),b=p.at(1);near(b.P,a.P);near(b.W,a.P*.012);near(b.Q,gas.n*gas.cp*150);});
test('Isochoric process: W=0, Q=ΔU',()=>{const gas=new IdealGas(1),p=new GasProcess({gas,T:300,V:.024,type:'isochoric',ratio:.5}),a=p.at(0),b=p.at(1);near(b.V,a.V);near(b.P,a.P/2);near(b.W,0);near(b.Q,b.dU);});
test('Carnot cycle: closes the state and satisfies first and second laws',()=>{{const c=new CarnotCycle({gas:new IdealGas(1),Th:600,Tc:300,V1:.01,ratio:2}),a=c.at(0),b=c.at(4);near(b.T,a.T);near(b.V,a.V);near(b.P,a.P);near(b.dU,0);near(b.dS,0);near(b.Q,c.Wnet);near(b.W,c.Wnet);near(b.Qin,c.Qh);near(b.Qout,c.Qc);near(c.efficiency,.5);near(b.dS-b.Qin/c.Th+b.Qout/c.Tc,0);}});
test('Carnot intermediate state boundaries and cumulative balance',()=>{const c=new CarnotCycle({gas:new IdealGas(.2),Th:500,Tc:250,V1:.02,ratio:1.8});for(const t of [0,.3,1,1.7,2,2.8,3,3.5,4]){const a=c.at(t);near(a.residual,0);near(a.dS-a.Qin/c.Th+a.Qout/c.Tc,0,1e-8);}for(let i=0;i<3;i++){const a=c.legs[i].at(1),b=c.legs[i+1].at(0);near(a.T,b.T);near(a.V,b.V);}});
test('Invalid gas and heat source conditions rejected',()=>{assert.throws(()=>new IdealGas(0));assert.throws(()=>new CarnotCycle({gas:new IdealGas(1),Th:300,Tc:300,V1:.01,ratio:2}));assert.throws(()=>new IdealGas(1).state(0,.01));});
const sandbox=vm.createContext({console,document:{getElementById:()=>({})},devicePixelRatio:1});
vm.runInContext(core+code('lab')+'\n'+`
function check(c,m){if(!c)throw Error(m);}
function close(a,b){return Math.abs(a-b)<1e-6*Math.max(1,Math.abs(b));}
for(const type of Object.keys(defs)){check(makeModel(type,defaults(type)),"default "+type);}
for(const type of Object.keys(typeNames)){
 const directions=PROCESS_DIRECTIONS[type];
 for(const direction of directions){
  const p=defaults("process");p.type=type;p.direction=direction;
  const thermal=temperatureDirection(direction),inc=["expand","heat"].includes(direction);p.end=(thermal?p.T:p.V)*(inc?2:.5);
  const m=makeModel("process",p),a=m.at(0),b=m.at(1);
  check(close(b.Q-b.W,b.dU),"first law");
  check(close(thermal?b.T:b.V*1000,p.end),"end state");
  if(type==="isothermal")check(close(a.T,b.T)&&close(b.dU,0),"isothermal");
  if(type==="isochoric")check(close(a.V,b.V)&&close(b.W,0),"isochoric");
  if(type==="isobaric")check(close(a.P,b.P),"isobaric");
  if(type==="adiabatic")check(close(b.Q,0),"adiabatic");
 }
}
let rejected=false;try{makeModel("process",{...defaults("process"),type:"free"});}catch{rejected=true;}check(rejected,"free removed");
const p=add("process",0,0),s=add("spring",5,0),c=add("circle",-5,0),q=add("carnot",0,5);
advance(1/120);check([p,s,c,q].every(o=>o.t>0),"shared time");
configure(s,s.params);check(s.t===0&&p.t>0,"independent reset");
for(let i=0;i<2400;i++)advance(1/120);
check([p,s,c,q].every(o=>o.done),"completed");
check(close(p.model.at(p.t/p.params.duration).V,.04),"end volume");
check(p.history.length<1300,"bounded history");
console.log("PASS: 8 tool models, all 10 allowed thermodynamic directions, invalid mode rejection, independent reset, shared clock, completed state and bounded recording");
`,sandbox);
console.log(tests+" legacy physical assertions passed.");
// DOM/Canvas adapter for handler and rendering smoke tests (not a real browser).
const ids=new Map(),noop=()=>{},ctx=new Proxy({measureText:s=>({width:s.length*7})},{get:(t,k)=>k in t?t[k]:noop,set:(t,k,v)=>(t[k]=v,true)});
class El{
 constructor(tag='div'){this.tagName=tag.toUpperCase();this.children=[];this.parentNode=null;this.firstChild={textContent:''};this.hidden=false;this.style={};this.dataset={};this.classList={add:noop,toggle:noop};this.value='';}
 set id(v){ids.set(v,this)} get id(){return [...ids].find(([k,e])=>e===this)?.[0]}
 set textContent(v){this.firstChild={textContent:v};this._text=v;} get textContent(){return this._text||'';}
 set innerHTML(v){this._html=v;for(const m of v.matchAll(/id="([^"]+)"/g)){let c=new El();c.id=m[1];this.append(c);}}
 append(...a){for(const e of a){e.parentNode=this;this.children.push(e);}}
 replaceChildren(...a){this.children=[];this.append(...a);}
 get valueAsNumber(){return Number(this.value);}
 getContext(){return ctx;}getBoundingClientRect(){return {width:1000,height:700,left:0,top:0};}
 addEventListener(){}setPointerCapture(){}click(){this.onclick?.();}
}
for(const m of html.matchAll(/id="([^"]+)"/g)){const e=new El();e.id=m[1];}
ids.get('speed').value='1';
const doc={getElementById:k=>ids.get(k),createElement:t=>new El(t),querySelectorAll:()=>[],addEventListener:noop};
const events=new Map(),scheduled=[];
const domVM=vm.createContext({console,document:doc,window:{addEventListener:(type,fn)=>events.set(type,fn)},events,scheduled,Option:class extends El{constructor(n,k){super('option');this.textContent=n;this.value=k;}},devicePixelRatio:1,innerWidth:1280,performance:{now:()=>0},requestAnimationFrame:fn=>scheduled.push(fn)});
vm.runInContext(core+code('lab')+code('render')+code('ui')+`
selectTool("process");clickAt(width/2,height*.75,0);
if(objects.length!==1||panelMode!=="settings")throw Error("placement");
$("field_type").value="isochoric";$("field_type").oninput();$("field_end").value="600";$("field_end").oninput();$("apply").onclick();
if(panelMode||objects[0].params.end!==600)throw Error("apply");
render();
const f=hits.at(-1),x=f.q.reduce((a,b)=>a+b.x,0)/f.q.length,y=f.q.reduce((a,b)=>a+b.y,0)/f.q.length;
clickAt(x,y,2);if(panelMode!=="result")throw Error("result");
closePanel();$("play").onclick();advance(1/120);$("play").onclick();const t=objects[0].t;$("step").onclick();if(objects[0].t<=t)throw Error("stepping");
keys.add("w");const z=camera.p.z;move(.1);if(camera.p.z>=z)throw Error("movement");
look(30,20);render();
openSettings(objects[0]);$("deleteOne").onclick();if(objects.length)throw Error("delete");
const a=add("motion",0,0,{...defaults("motion"),mode:"fall",height:5});for(let i=0;i<400;i++)advance(1/120);
if(!a.done||Math.abs(a.model.bodies[0].velocity.y+Math.sqrt(2*9.81*4.6))>1e-6)throw Error("fall impact velocity");
console.log("PASS: mocked DOM placement, process selection, apply, geometric picking, result, playback, step, movement, deletion, and exact fall impact velocity.");
`,domVM);

// Exercise the registered key events and the two frame loops, including a failed chart.
vm.runInContext(`
objects=[];simTime=0;accum=0;closePanel();keys.clear();last=0;lastResult=0;setPlaying(false);
const spring=add("spring",0,0),circle=add("circle",3,0),gas=add("process",-3,0);
let prevented=false;
const input={key:" ",code:"Space",preventDefault:()=>{prevented=true;}};
const y0=camera.p.y;
events.get("keydown")(input);move(.5);events.get("keyup")(input);
if(!prevented||camera.p.y<=y0||playing||keys.has("space"))throw Error("Space must ascend without toggling simulation");
const qInput={key:"q",code:"KeyQ",preventDefault:()=>{}};
events.get("keydown")(qInput);move(.5);events.get("keyup")(qInput);
if(Math.abs(camera.p.y-y0)>1e-8)throw Error("Q must descend");
setPlaying(true);frame(100);
const time1=objects.map(o=>o.t);
openResult(gas);if(!playing||panelMode!=="result")throw Error("opening results paused the world");
for(let i=1;i<=8;i++){frame(100+i*100);resultFrame(100+i*100);}
if(objects.some((o,i)=>o.t<=time1[i]))throw Error("one of the tools stalled while results were open");
if(!($("resultStatus").textContent.includes("전체 시간 재생 중")))throw Error("global play state not shown");
const oldDraw=drawChart;drawChart=()=>{throw Error("simulated chart exception");};
const time2=objects.map(o=>o.t);
resultFrame(1100);frame(1100);resultFrame(1300);frame(1200);
if(objects.some((o,i)=>o.t<=time2[i])||!playing)throw Error("chart failure stopped the world");
if(!$("resultNote").textContent.includes("실험은 계속"))throw Error("chart error should be reported");
drawChart=oldDraw;refreshResult();
const y1=camera.p.y;events.get("keydown")(input);move(.25);events.get("keyup")(input);if(camera.p.y<=y1)throw Error("flight blocked by result panel");
closePanel();setPlaying(false);const time3=objects.map(o=>o.t);frame(1400);
if(objects.some((o,i)=>o.t!==time3[i]))throw Error("explicit pause should stop all tools");
if(!scheduled.includes(frame)||!scheduled.includes(resultFrame))throw Error("frame loops must reschedule independently");
console.log("PASS: Space/Q movement, live result panel on three tools, chart failure isolation, and explicit pause.");
`,domVM);

// v1.2 expanded input and spatial ranges.
vm.runInContext(`
const extremeSpring=makeModel("spring",{...defaults("spring"),mass:.01,k:2000,x:100,v:100,duration:300});
const E0=extremeSpring.mechanical();for(let i=0;i<36000;i++)extremeSpring.step();
check(close(extremeSpring.mechanical(),E0),"extreme spring energy over 300 seconds");
const fastCollision=makeModel("collision",{...defaults("collision"),m1:.01,m2:1000,v1:100,v2:-100});
const P0=fastCollision.momentum().x,K0=fastCollision.kinetic();for(let i=0;i<120;i++)fastCollision.step();
check(fastCollision.collisionCount===1&&close(fastCollision.momentum().x,P0)&&close(fastCollision.kinetic(),K0),"expanded collision conservation");
for(const type of Object.keys(typeNames)){
 const p=defaults("process");p.type=type;p.n=1000;p.T=1;p.V=.01;p.duration=300;
 p.direction=type==="isochoric"?"heat":"expand";p.end=type==="isochoric"?20000:10000;
 const m=makeModel("process",p),b=m.at(1);check([b.V,b.T,b.P,b.Q,b.W,b.dU].every(Number.isFinite),"finite extreme thermal "+type);
 check(close(b.Q-b.W,b.dU),"first law extreme "+type);
}
const largeCarnot=makeModel("carnot",{...defaults("carnot"),n:1000,Th:20000,Tc:1,V:10000,ratio:100,duration:300});
check(close(largeCarnot.at(4).Q,largeCarnot.Wnet)&&close(largeCarnot.at(4).dU,0),"extreme Carnot cycle");
let invalid=false;try{makeModel("process",{...defaults("process"),type:"isochoric",direction:"heat",end:20001});}catch{invalid=true;}check(invalid,"upper temperature rejected");
objects=[];const long=add("circle",0,0,{...defaults("circle"),duration:300,r:100,v:100});for(let i=0;i<36000;i++)advance(1/120);
check(long.done&&close(long.t,300)&&long.history.length<=6002,"long duration bounded history");
console.log("PASS: expanded parameter extremes, 300-second spring conservation, high-speed collision, extreme heat cycles and long-duration recording.");
`,sandbox);
vm.runInContext(`
objects=[];camera.p=V(0,3.4,9);keys.clear();keys.add("space");keys.add("shift");move(30);keys.clear();
if(camera.p.y!==500)throw Error("height range");
camera.pitch=-.6;render();if(!rayGround(width/2,height/2))throw Error("high-altitude placement");
for(let i=0;i<64;i++){const p=V(i*3,0,0);if(!validPlace(p))throw Error("expanded tool capacity");add("circle",p.x,p.z);}
if(validPlace(V(1000,0,0)))throw Error("tool limit");
render();console.log("PASS: expanded camera altitude, placement distance and 64-tool capacity.");
`,domVM);
