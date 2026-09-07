import assert from 'node:assert/strict';
import {test} from 'node:test';
import {readFileSync,readdirSync,existsSync} from 'node:fs';
import {resolve,dirname,extname,relative,sep} from 'node:path';
import {fileURLToPath} from 'node:url';
const root=dirname(fileURLToPath(import.meta.url));
const read=p=>readFileSync(resolve(root,p),'utf8').replace(/^\uFEFF/,'');
function exactCase(path){
 let current=root;
 for(const part of relative(root,path).split(sep)){assert(readdirSync(current).includes(part),'Linux filename case mismatch: '+path);current=resolve(current,part)}
}
const walk=dir=>readdirSync(resolve(root,dir),{withFileTypes:true}).flatMap(e=>e.isDirectory()?walk(dir+'/'+e.name):[dir+'/'+e.name]);
test('local source imports resolve with exact Linux filename casing',()=>{
 const files=[...walk('app'),...walk('components'),...walk('hooks'),...walk('lib'),'vite.config.ts','next.config.ts'].filter(f=>['.ts','.tsx','.mjs','.js'].includes(extname(f)));
 for(const file of files){
  for(const match of read(file).matchAll(/(?:from\s*|import\s*\(\s*|import\s*)['"]([^'"]+)['"]/g)){
   const spec=match[1];if(!spec.startsWith('.')&&!spec.startsWith('@/'))continue;
   const base=spec.startsWith('@/')?resolve(root,spec.slice(2)):resolve(root,dirname(file),spec);
   const target=[base,...['.ts','.tsx','.js','.mjs','.json','/index.ts','/index.tsx'].map(ext=>base+ext)].find(p=>existsSync(p)&&extname(p));
   assert(target,file+': unresolved '+spec);exactCase(target);
  }
 }
});
test('all farm assets are local, present and use exact Linux filename casing',()=>{
 const source=read('app/farm-visuals.ts');
 const names=[...source.matchAll(/loadTexture\('([^']+)'/g)].map(m=>'public/assets/farm/'+m[1]);
 names.push('public/assets/farm/field-sky.hdr');assert.equal(names.length,4);
 for(const name of names){const path=resolve(root,name);exactCase(path);assert(readFileSync(path).length>1000)}
});
test('portable scripts and lockfile contain no local Windows dependency paths',()=>{
 const pkg=JSON.parse(read('package.json'));
 for(const command of Object.values(pkg.scripts))assert(!/[A-Za-z]:\\|powershell|\.cmd\b/.test(command));
 assert(!/(?:file:|link:)[A-Za-z]:|D:\\\\/.test(read('pnpm-lock.yaml')));
 assert(!read('vite.config.ts').includes('.openai'),'Public build must not require local hosting configuration');
});
