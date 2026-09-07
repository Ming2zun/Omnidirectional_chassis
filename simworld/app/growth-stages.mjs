// Stage presets are illustrative morphology, not calibrated crop growth predictions.
export const GROWTH_STAGES = Object.freeze([
  {id:'seedling',name:'苗期',height:[.15,.28],radius:.11,branches:0,leafSize:.055,description:'子叶展开，真叶初生；地面与行间清晰可见。',features:'矮苗 · 子叶 · 少量真叶'},
  {id:'squaring',name:'蕾期',height:[.45,.70],radius:.24,branches:5,leafSize:.12,description:'枝叶逐渐展开，果枝上出现绿色花蕾。',features:'分枝 · 绿叶 · 花蕾'},
  {id:'flowering',name:'花期',height:[.80,1.15],radius:.34,branches:7,leafSize:.16,description:'淡黄色新花与粉色老花并存，少量幼铃形成。',features:'茂密枝叶 · 淡黄花 · 粉花'},
  {id:'boll',name:'结铃期',height:[1.05,1.40],radius:.38,branches:7,leafSize:.17,description:'闭合青铃逐渐膨大，叶片仍保持较高覆盖。',features:'饱满青铃 · 铃壳棱线 · 绿叶'},
  {id:'opening',name:'吐絮期',height:[1.05,1.45],radius:.34,branches:7,leafSize:.15,description:'成熟棉铃开裂露絮，部分叶片变黄、脱落。',features:'白色棉絮 · 开裂铃壳 · 黄叶'},
]);
export const DEFAULT_GROWTH_STAGE='opening';
export const LIDAR_HEIGHT=.85;
export function getGrowthStage(id){const stage=GROWTH_STAGES.find(s=>s.id===id);if(!stage)throw new RangeError('未知生长阶段：'+String(id));return stage;}
export const trait=(index,salt=0)=>{const n=Math.sin((index+1)*127.1+salt*311.7)*43758.5453;return n-Math.floor(n);};
export function cropProfile(index,id){const s=getGrowthStage(id);return {height:s.height[0]+trait(index,1)*(s.height[1]-s.height[0]),radius:s.radius*(.9+trait(index,2)*.1)};}

// Build deterministic transforms. Roots and each plant's relative vigor stay fixed.
export function buildCropRecords(plants,id){
  const stage=getGrowthStage(id),records={stems:[],leaves:[],cotyledons:[],buds:[],bolls:[],petals:[],centers:[],cotton:[],husks:[]};
  const put=(type,p,s,r=[0,0,0],c='#ffffff')=>records[type].push({p,s,r,c});
  const branch=(a,b,r,c)=>records.stems.push({a,b,radius:r,c});
  plants.forEach((plant,i)=>{
    const {height,radius}=cropProfile(i,id),x=plant.x,z=plant.z,a0=trait(i,3)*Math.PI*2;
    const leanX=(trait(i,4)-.5)*height*.055,leanZ=(trait(i,5)-.5)*height*.055;
    const stemColor=id==='opening'?'#776043':'#617441';
    branch([x,0,z],[x+leanX,height*.94,z+leanZ],id==='seedling'?.005:height*.014,stemColor);
    if(id==='seedling'){
      for(let k=0;k<2;k++){
        const a=a0+k*Math.PI;
        put('cotyledons',[x+Math.cos(a)*.038,height*.34,z+Math.sin(a)*.038],[.043,.009,.027],[.1,a,.13], '#76913e');
        const b=a+.7;
        put('leaves',[x+Math.cos(b)*.028,height*(.70+k*.18),z+Math.sin(b)*.028],[.038+k*.012,.045+k*.012,.04],[-.85,b,.1],'#668b39');
      }
      return;
    }
    for(let j=0;j<stage.branches;j++){
      const a=a0+j*2.39996,rnd=trait(i,j+10),level=height*(.22+j*.083);
      const spread=radius*(.48+trait(i,j+20)*.26),bx=x+Math.cos(a)*spread,bz=z+Math.sin(a)*spread,by=Math.min(height-.09,level+height*.14);
      branch([x+leanX*.5,level,z+leanZ*.5],[bx,by,bz],height*.005,stemColor);
      const leafCount=id==='opening'?(rnd>.55?1:0):2;
      for(let l=0;l<leafCount;l++){
        const sz=stage.leafSize*(.7+trait(i,j*3+l+50)*.3),la=a+l*1.7;
        put('leaves',[bx-Math.cos(la)*.035,by-.025-l*.04,bz-Math.sin(la)*.035],[sz,sz*1.06,sz],[-.5-trait(i,j+70),la,.25],id==='opening'?(rnd>.8?'#8c8049':'#6d773e'):['#527733','#668d3c','#729144'][j%3]);
      }
      if(id==='squaring'||(id==='flowering'&&j>=4)){
        put('buds',[bx,by+.021,bz],[.027,.047,.027],[.1,a,.15],'#567c35');
        for(let k=0;k<3;k++)put('husks',[bx,by-.005,bz],[.029,.047,.014],[.5,a+k*2.094,.2],'#42662d');
      }
      if(id==='boll'||(id==='flowering'&&j===0)||(id==='opening'&&j===6&&rnd>.65)){
        const size=id==='flowering'?.036:.070+trait(i,j+90)*.02;
        put('bolls',[bx,by+.025,bz],[size,size*1.18,size],[.1,a,.1],['#617a38','#6c853f','#7b8c45'][j%3]);
        for(let k=0;k<3;k++)put('husks',[bx,by-.02,bz],[.043,.06,.025],[.7,a+k*2.094,.4],'#5b6e33');
      }
      if(id==='flowering'&&j>=1&&j<=3){
        const color=(j===3&&rnd>.2)?'#d8969e':'#f1e3a8';
        for(let k=0;k<5;k++){
          const a=k*Math.PI*2/5,extent=.046;
          put('petals',[bx+Math.cos(a)*extent,by+.025,bz+Math.sin(a)*extent],[.065,.018,.082],[-.22,a,.10],color);
        }
        put('centers',[bx,by+.047,bz],[.021,.027,.021],[0,0,0],'#d2a135');
      }
      if(id==='opening'&&!(j===6&&rnd>.65)){
        const size=.073+trait(i,j+100)*.022;
        for(let k=0;k<4;k++){
          const b=k*Math.PI/2+a,ox=Math.cos(b)*.047,oz=Math.sin(b)*.047;
          put('cotton',[bx+ox,by+.035,bz+oz],[size,size*(1.05+trait(i,k+j+200)*.22),size],[rnd,b,rnd],['#f8f4e9','#ded8c7','#eae5d7'][k%3]);
          put('husks',[bx+ox*.65,by-.025,bz+oz*.65],[.048,.095,.024],[.65,b,.4],'#65503a');
        }
      }
    }
  });
  return records;
}
