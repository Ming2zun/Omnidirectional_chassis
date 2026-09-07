// @ts-nocheck
import * as T from 'three';
import {buildCropRecords,DEFAULT_GROWTH_STAGE,getGrowthStage} from './growth-stages.mjs';

// One persistent set of GPU buffers; stage changes update instance data only.
export function createCropVisuals(parent,plants,fiberTexture){
  const root=new T.Group();root.name='cotton-growth-stages';parent.add(root);
  const standard=()=>new T.MeshStandardMaterial({color:'#ffffff',roughness:.94});
  const leafMaterial=standard();leafMaterial.side=T.DoubleSide;
  const cottonMaterial=new T.MeshPhysicalMaterial({color:'#f1eddf',roughness:1,sheen:.6,sheenColor:'#fff8eb',sheenRoughness:1,bumpMap:fiberTexture,bumpScale:.008});
  const vertices=[0,0,0],uvs=[.5,.5],indices=[];
  for(let i=0;i<=30;i++){
    const a=i/30*Math.PI*2,r=.72+.28*Math.cos(a*5);
    vertices.push(Math.cos(a)*r,Math.sin(a)*r,-.18*r*r+.035*Math.cos(a*10));uvs.push(.5+Math.cos(a)*r*.5,.5+Math.sin(a)*r*.5);
    if(i<30)indices.push(0,i+1,i+2);
  }
  const leaf=new T.BufferGeometry();leaf.setAttribute('position',new T.Float32BufferAttribute(vertices,3));leaf.setAttribute('uv',new T.Float32BufferAttribute(uvs,2));leaf.setIndex(indices);leaf.computeVertexNormals();
  const cotton=new T.SphereGeometry(1,8,6),boll=new T.SphereGeometry(1,14,10);
  for(let i=0;i<cotton.attributes.position.count;i++){
    const p=new T.Vector3().fromBufferAttribute(cotton.attributes.position,i),s=1+Math.sin(p.x*11+p.z*7)*Math.cos(p.y*13)*.055;
    cotton.attributes.position.setXYZ(i,p.x*s,p.y*s,p.z*s);
  }
  cotton.computeVertexNormals();
  for(let i=0;i<boll.attributes.position.count;i++){
    const p=new T.Vector3().fromBufferAttribute(boll.attributes.position,i),a=Math.atan2(p.z,p.x),r=1-.075*Math.pow(.5+.5*Math.cos(a*5),8);
    boll.attributes.position.setXYZ(i,p.x*r,p.y,p.z*r);
  }
  boll.computeVertexNormals();
  const spec={
    stems:[new T.CylinderGeometry(.7,1,1,5),standard(),plants.length*8],
    leaves:[leaf,leafMaterial,plants.length*14],
    cotyledons:[new T.SphereGeometry(1,10,7),standard(),plants.length*2],
    buds:[new T.SphereGeometry(1,8,6),standard(),plants.length*5],
    bolls:[boll,standard(),plants.length*7],
    petals:[new T.SphereGeometry(1,10,7),standard(),plants.length*15],
    centers:[new T.SphereGeometry(1,8,6),standard(),plants.length*3],
    cotton:[cotton,cottonMaterial,plants.length*28],
    husks:[new T.ConeGeometry(1,1,4,1),standard(),plants.length*28],
  };
  const meshes={};
  for(const [name,[geometry,material,capacity]] of Object.entries(spec)){
    const m=new T.InstancedMesh(geometry,material,capacity);m.name='crop-'+name;m.count=0;m.castShadow=true;m.receiveShadow=true;
    m.instanceMatrix.setUsage(T.DynamicDrawUsage);m.instanceColor=new T.InstancedBufferAttribute(new Float32Array(capacity*3),3).setUsage(T.DynamicDrawUsage);
    // A fixed field bound avoids expensive bounding-sphere scans after every switch.
    m.boundingSphere=new T.Sphere(new T.Vector3(0,.8,0),28);root.add(m);meshes[name]=m;
  }
  const dummy=new T.Object3D(),up=new T.Vector3(0,1,0),color=new T.Color();let current=null;
  function setStage(id){
    getGrowthStage(id);if(id===current)return;
    const records=buildCropRecords(plants,id);
    for(const [name,items] of Object.entries(records)){
      const m=meshes[name];if(items.length>m.instanceMatrix.count)throw Error('Crop buffer capacity exceeded');
      items.forEach((r,i)=>{
        dummy.rotation.set(0,0,0);
        if(name==='stems'){
          const a=new T.Vector3(...r.a),b=new T.Vector3(...r.b),direction=b.clone().sub(a);
          dummy.position.copy(a.add(b).multiplyScalar(.5));dummy.scale.set(r.radius,direction.length(),r.radius);dummy.quaternion.setFromUnitVectors(up,direction.normalize());
        }else{dummy.position.set(...r.p);dummy.scale.set(...r.s);dummy.rotation.set(...r.r);}
        dummy.updateMatrix();m.setMatrixAt(i,dummy.matrix);m.setColorAt(i,color.set(r.c));
      });
      m.count=items.length;m.visible=items.length>0;m.instanceMatrix.needsUpdate=true;m.instanceColor.needsUpdate=true;
    }
    current=id;
  }
  setStage(DEFAULT_GROWTH_STAGE);
  return {setStage,stage:()=>current};
}
