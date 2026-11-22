// UI logic checks without a browser. All edits stay in memory as synthetic drafts.
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const html=fs.readFileSync(process.argv[2],'utf8');
const source=html.match(/<script>([\s\S]*)<\/script>/)[1];
const fields=new Map();let downloaded=0;
function element(tag='div'){return {tag,value:'',checked:false,files:[],children:[],
  append(...items){this.children.push(...items)},replaceChildren(...items){this.children=items},
  setAttribute(k,v){this[k]=v},click(){downloaded++}}}
const document={getElementById(id){if(!fields.has(id))fields.set(id,element());return fields.get(id)},
  createElement:element,createElementNS:(_,tag)=>element(tag),createTextNode:text=>({text})};
document.getElementById('link').value='0';
const context=vm.createContext({document,structuredClone,Blob,URL:{createObjectURL:()=> 'blob:synthetic-test'},
 crypto:require('crypto').webcrypto,console});
vm.runInContext(source,context);
assert(document.getElementById('map').children.length>10);
for(const [key,value] of Object.entries({count:'1',start:'10',end:'20',reviewer:'SYNTHETIC_UI_TEST'}))document.getElementById(key).value=value;
vm.runInContext("for(const c of claims)$('check_'+c).checked=true; $('save').onclick()",context);
assert.equal(vm.runInContext('policies.policies[0].verification.status',context),'DRAFT');
assert.equal(vm.runInContext('policies.policies[0].same_direction_lane_count',context),1);
const before=vm.runInContext('JSON.stringify(policies.policies[0])',context);
document.getElementById('end').value='999999';document.getElementById('save').onclick();
assert.equal(vm.runInContext('JSON.stringify(policies.policies[0])',context),before);
document.getElementById('link').value='15';document.getElementById('link').onchange();
assert.equal(vm.runInContext('imageEvidence',context),null);
assert.equal(document.getElementById('count').value,''); // proposed_count is not a measurement
document.getElementById('export').onclick();assert.equal(downloaded,1);
console.log(JSON.stringify({status:'PASS',validation_kind:'UI_LOGIC_WITH_DOM_STUB_NOT_RENDERED_BROWSER',
 checks:['map_and_boundaries_render_calls','draft_only_export','range_validation','link_change_clears_image_evidence','no_estimate_as_measured_count']},null,2));
