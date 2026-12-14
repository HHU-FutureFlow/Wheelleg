// 仅在总装点云文件加载失败时回退到程序生成的轮腿示意件。Y 向上、Z 沿轮轴。
// 每个点依次存 x、y、z、亮度，模型以原点为中心，最大跨度约 3 个单位。
export function sampleWheelLeg(): Float32Array {
  const data:number[]=[];
  let seed=731;
  const rand=()=>((seed=Math.imul(1664525,seed)+1013904223>>>0)/4294967296);
  const tau=Math.PI*2;
  function point(x:number,y:number,z:number,light:number) {
    data.push(x,y,z,light*(.42+.58*rand()));
  }
  // 用稀疏面和高密度棱边保留结构轮廓，视角变化时不重新随机采样。
  function box(x:number,y:number,z:number,w:number,h:number,d:number,angle=0,light=1){
    const c=Math.cos(angle),s=Math.sin(angle);
    const count=Math.ceil(820*(w*h+w*d+h*d)+105*(w+h+d));
    for(let i=0;i<count;i++){
      const v=[rand()-.5,rand()-.5,rand()-.5];
      const face=rand()*(w*h+w*d+h*d);
      const axis=face<w*h?2:face<w*h+w*d?1:0;
      v[axis]=rand()>.5?.5:-.5;
      const edge=i%3===0;
      if(edge)v[(axis+1+(i%2))%3]=rand()>.5?.5:-.5;
      point(x+w*v[0]*c-h*v[1]*s,y+h*v[1]*c+w*v[0]*s,z+d*v[2],light*(edge?1.22:axis===1?.73:.51));
    }
  }
  function rim(x:number,y:number,z:number,r:number,depth:number,light=1){
    const count=Math.ceil(r*(1800+depth*7400));
    for(let i=0;i<count;i++){
      const angle=rand()*tau;
      const side=i%3===0;
      const radius=r*(side?1-.14*rand():1);
      point(x+radius*Math.cos(angle),y+radius*Math.sin(angle),z+depth*(side?(rand()>.5?.5:-.5):rand()-.5),light*(side?1.35:.76));
    }
  }
  function rod(x:number,y:number,u:number,v:number,z:number,w:number){
    const l=Math.hypot(u-x,v-y),a=Math.atan2(v-y,u-x);
    box((x+u)/2,(y+v)/2,z,l,w,.08,a,1.12);
    for(let i=0;i<950;i++){
      const t=rand(),side=(i%2?1:-1)*w*.48;
      point(x+(u-x)*t-side*Math.sin(a),y+(v-y)*t+side*Math.cos(a),z+.08*(rand()-.5),1.2);
    }
    box((x+u)/2,(y+v)/2,z+Math.sign(z)*.052,l*.74,w*.38,.018,a,.6);
  }

  box(0,.61,0,1.6,.31,1.35,0,.67);
  box(-.04,.81,0,1.79,.07,1.41);
  box(-.19,.94,0,.88,.18,.92,0,.68);
  box(.52,.94,0,.36,.16,.54);
  for(let i=0;i<12;i++)box(-.56+i*.064,1.04,0,.016,.025,.65,0,.82);
  for(const side of [-1,1]){
    const z=side*.85;
    box(0,.45,z*.8,1.74,.08,.11);
    for(const sign of [-1,1]){
      const hip=sign*.46,knee=sign*1.06;
      rim(hip,.62,z,.225,.31);
      rim(hip,.62,z+side*.17,.151,.045);
      rim(hip,.62,z+side*.19,.082,.07);
      rod(hip,.62,knee,.05,z+side*.12,.13);
      rim(knee,.05,z+side*.12,.099,.15);
      rod(knee,.05,.04,-.68,z+side*.09,.093);
      box(sign*.81,.65,z*.56,.08,.48,.09,0,.8);
    }
    const axle=z+side*.27;
    rim(.04,-.68,axle,.49,.21);
    rim(.04,-.68,axle,.435,.23,.85);
    rim(.04,-.68,axle,.35,.18);
    rim(.04,-.68,axle,.165,.27);
    rim(.04,-.68,axle,.077,.30);
    for(let i=0;i<12;i++){
      const a=i*tau/12;
      box(.04+.252*Math.cos(a),-.68+.252*Math.sin(a),axle,.19,.034,.112,a+.22,.82);
    }
    for(let i=0;i<48;i++){
      const a=i*tau/48;
      box(.04+.49*Math.cos(a),-.68+.49*Math.sin(a),axle,.019,.026,.196,a,.62);
    }
  }
  return new Float32Array(data);
}
