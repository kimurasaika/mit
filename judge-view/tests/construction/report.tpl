<!doctype html>
<html lang="th">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SafeFlow · ทดลองท่าทำงาน</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f2f5f6;color:#182835;font:16px/1.55 "Leelawadee UI",Tahoma,sans-serif}
main,header div{max-width:1150px;padding:0 24px;margin:auto}
header{background:#0c2332;color:white;padding:21px 0 36px}header div>strong{color:#58e6ba;font:bold 22px Arial}
header span{color:#bfdae5;font:13px Arial;letter-spacing:1.4px;float:right;padding-top:8px}
h1{font-size:clamp(24px,3vw,36px);margin:25px 0 6px}header p{color:#c8dfe9;margin:0}
article,.card{background:white;border:1px solid #dbe4e6;border-radius:15px;padding:20px;margin:18px 0}
h2{font-size:21px;margin:0 0 8px}p{margin:6px 0}small,.note{color:#52697c;font-size:14px}
.pick{margin-top:-15px;border-top:4px solid #1aa687}
select,button{font:inherit;cursor:pointer;color:inherit;background:#f6f9fa;border:1px solid #cbd6de;border-radius:9px;padding:8px 14px;max-width:100%}
button:hover,select:hover{border-color:#14856d}button.active{background:#15374b;color:white}
.flex{display:flex;gap:8px;align-items:center;flex-wrap:wrap}select{font-weight:bold;flex:1;min-width:190px}
#time{margin:15px 0 8px}#time button{flex:1;min-width:55px;font-size:14px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:28px;margin-top:18px}
.row{display:grid;grid-template-columns:145px 1fr 44px;align-items:center;gap:10px;font-size:14px;margin:10px 0}
.row b{text-align:right;font:600 15px Arial}.bar{border-radius:5px;height:11px;background:#edf1f3;overflow:hidden}.bar i{display:block;height:100%;background:#2568a9;border-radius:5px;transition:width .18s}
#alert{padding:12px 15px;background:#fff3df;color:#83410d;border-radius:8px;margin-top:18px}
#example{font-weight:bold;color:#104c43;margin-top:12px}
label{font-weight:bold}table{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums;text-align:right;white-space:nowrap}
th,td{padding:10px 12px;border-bottom:1px solid #e4eaed}th{background:#f3f6f8;color:#52697c;font-weight:600}td:first-child,th:first-child{text-align:left}
tbody tr:first-child{color:#086756;font-weight:bold}.scroll{overflow:auto;margin:14px 0}
details{margin:10px 0}summary{cursor:pointer;font-weight:bold}li{margin:8px 0}
a{color:#006d58}footer{margin:20px 0 40px;color:#4e6473;font-size:13px}
@media(max-width:740px){.grid{grid-template-columns:1fr;gap:8px}main,header div{padding:0 12px}article{padding:15px}header span{font-size:10px;letter-spacing:.5px}.row{grid-template-columns:128px 1fr 35px}.flex label{width:100%}#time button{padding:6px 8px;min-width:45px}select{width:100%}}
</style>
<header><div><strong>SafeFlow</strong><span>MOTION LAB &nbsp; / &nbsp; SIMULATION</span>
<h1>ท่าไหนแยกได้จากเซนเซอร์ต้นแขน</h1>
<p>สัญญาณจำลอง 25 Hz · 42 สถานการณ์ · ท่าละ 200 รอบ · ผลบนอุปกรณ์จริงยังต้องทดสอบ</p></div></header>
<main>
<article class="pick">
<h2>แนะนำให้ทดลองเพิ่ม “ชูต้นแขนสูงค้าง” ในช่อง Work</h2>
<p>วัดมุมต้นแขนเทียบกับท่ายืนปล่อยแขนติดต่อกัน 4 วินาที ผู้สวมอาจกำลังถือชิ้นงาน ทาสี หรือเจาะเหนือศีรษะ เซนเซอร์จุดเดียวระบุชนิดเครื่องมือไม่ได้</p>
<div class="scroll"><table><thead><tr><th>ป้ายที่ประเมิน</th><th>ขึ้นถูก / ขึ้นทั้งหมด</th><th>ความแม่นเมื่อขึ้นป้าย</th><th>ตรวจพบจากเคสเป้าหมาย</th><th>ขึ้นผิด</th></tr></thead><tbody id="scores"></tbody></table></div>
<p class="note">วัดที่วินาที 10 ของแต่ละรอบ ตัวเลขขึ้นกับสัดส่วนท่าในชุดจำลอง สองแถวแรกเป็นเกณฑ์ทดลองที่ประเมินแยกจากป้ายเดิม ป้าย “กระแทกซ้ำ” รวมการปรบมือและเคาะโต๊ะด้วย</p>
</article>
<article>
<div class="flex"><label for="scene">เลือกสถานการณ์</label><select id="scene"></select><button id="prev" aria-label="ท่าก่อนหน้า">←</button><button id="next" aria-label="ท่าถัดไป">→</button></div>
<div id="time" class="flex"></div>
<small id="phase"></small>
<div class="grid"><div><h2>ท่าหลักที่หน้า Live แสดง</h2><div id="base"></div></div>
<div><h2>ป้ายงานที่ตรวจพบ</h2><div id="tags"></div><small>สีเขียวคือป้ายทดลอง สีเทาคือป้ายเดิม คิดแยกกัน</small></div></div>
<div id="alert"></div><p id="example"></p>
</article>
<article>
<h2>ก่อนและหลังเพิ่มป้ายทดลอง</h2>
<p id="parity"></p>
<p class="note">ตัวตรวจใหม่อ่านข้อมูลอย่างเดียว โดยเก็บป้ายงานแยกจากท่าหลัก จึงไม่เปลี่ยนภาพคนหรือระบบเตือน ป้ายผิดยังเกิดได้ และความแม่นของทุกงานรวมกันอาจต่างจากเดิม</p>
<details><summary>ผลท่าหลักที่วินาที 10</summary><div class="scroll"><table><thead><tr><th>ท่าที่กำหนดไว้</th><th>ก่อนเพิ่ม</th><th>หลังเพิ่ม</th></tr></thead><tbody id="primary"></tbody></table></div>
<p class="note">การล้มนับเฉพาะกรณีเข้าโหมดตรวจการล้ม สถานะ “อาจล้ม” แยกต่างหาก กลุ่มนี้ไม่รวมท่าทำงานที่ยังไม่มีคำตอบเดียว เช่น นั่งตอกตะปู</p></details>
<details><summary>วิธีทดสอบและข้อจำกัด</summary><ul>
<li>ใช้คลาสจากเฟิร์มแวร์ชุดทีมและตัวเลือกสถานะบนหน้า Live จริง ประมวลผลเวกเตอร์ความเร่งสังเคราะห์ที่จำลองมุมแขน แรงเหวี่ยง แรงกระแทก และสัญญาณรบกวน ไม่มีข้อมูลจากเสา BLE และไม่มีการสั่งงานบอร์ด</li>
<li>ชุดพัฒนาใช้ค่าเริ่มสุ่ม 9221 ชุดประเมินใช้ 48491 เพิ่มความคลาดเคลื่อนการติดตั้งสูงสุด 13° และเปลี่ยนความถี่การทำงาน จังหวะ และแรงกระแทก ทั้งสองชุดใช้แบบจำลองการเคลื่อนไหวเดียวกัน</li>
<li>แต่ละรอบเริ่มด้วยช่วงเตรียม 6 วินาที ทำท่า 10 วินาที แล้วพัก 4 วินาที แสดงทุก 2 วินาทีตั้งแต่เริ่มทำท่า การนั่งตอกเริ่มจากนั่ง ส่วนท่าเปลี่ยนกิจกรรมเริ่มด้วยงานก่อนหน้า</li>
<li>ชูแขนสูงใช้มุมเฉลี่ยอย่างน้อย 120° ครบสี่ช่วง ช่วงละ 1 วินาที กระแทกซ้ำใช้การเปลี่ยนความเร่งฉับพลันอย่างน้อย 4 ครั้งใน 4 วินาที และส่วนเบี่ยงเบนมาตรฐานของช่วงห่างไม่เกิน 34% ของค่าเฉลี่ย ทั้งสองป้ายหยุดแสดงเมื่อมีเหตุล้มหรือข้อมูลกำกวม</li>
<li>คำตอบอ้างอิงมาจากประเภทสถานการณ์ ท่าเดินถือของ เข็นรถ และดูโทรศัพท์ตั้งใจใช้สัญญาณเดียวกัน เพื่อทดสอบว่าระบุสิ่งที่อยู่ในมือได้หรือไม่ ห้ามนำจำนวนครั้งจากสัญญาณจำลองไปประมาณความถี่การเตือนจริงในไซต์งาน</li>
</ul><div id="truth"></div></details>
</article>
<footer>SafeFlow · การทดสอบซอฟต์แวร์ด้วยข้อมูลจำลอง · ยังไม่มีผลยืนยันกับผู้สวมจริง</footer>
</main>
<script>
const d=/*DATA*/;
const $=id=>document.getElementById(id), names=Object.keys(d.scenes);
const tags={high:"ชูต้นแขนสูงค้าง",strike:"กระแทกซ้ำ",hammer:"ตอกค้อน (เดิม)",carry:"ถือของ (เดิม)"};
const words={walking:"เดิน",still:"นิ่ง",sit:"นั่ง",lie:"นอน",moving:"เคลื่อนไหวอื่น",impact:"ตรวจแรงกระแทก",possible:"อาจล้ม",fall:"ตรวจการล้ม",unknown:"ยังไม่ชัดเจน"};
const pct=(a,b)=>(100*a/b).toFixed(1)+"%";
const tr=items=>"<tr>"+items.map(x=>"<td>"+x+"</td>").join("")+"</tr>";
for(const [key,v] of Object.entries(d.tests)){
 $("scores").innerHTML+=tr([tags[key],v.tp+" / "+(v.tp+v.fp),pct(v.tp,v.tp+v.fp),v.tp+" / "+(v.tp+v.fn)+" · "+pct(v.tp,v.tp+v.fn),v.fp]);
 $("truth").innerHTML+="<p><b>"+tags[key]+"</b> · "+d.targets[key].map(k=>d.scenes[k].name).join(" / ")+"</p>";
}
for(const [key,v] of Object.entries(d.comparisons)) $("primary").innerHTML+=tr([d.scenes[key].name,v.before+" / "+v.n,v.after+" / "+v.n]);
$("parity").textContent="ตรวจ "+d.total.toLocaleString("en-US")+" ช่วงเวลาใน 8,400 รอบ พบว่าผลท่าหลักเปลี่ยน "+d.changes+" ครั้ง";
names.forEach(k=>$("scene").add(new Option(d.scenes[k].name,k)));
$("scene").value="hammer_seated";
let t=10;
const bar=(label,v,n,c)=>'<div class="row"><span>'+label+'</span><div class="bar"><i style="width:'+pct(v,n)+';background:'+c+'"></i></div><b>'+v+'</b></div>';
const examples={hammer_seated:"ขณะนั่งตอก แขนยังขยับอยู่ เส้นทางการเคลื่อนที่ของแขนเพียงอย่างเดียวบอกไม่ได้ว่าลำตัวนั่งหรือยืน",hammer_other_arm:"เมื่อสวมเซนเซอร์คนละข้างกับค้อน แรงกระแทกที่ส่งถึงเซนเซอร์อาจเบามาก",hammer_to_walk:"สถานะตรวจล้มจากช่วงตอกอาจค้างมาถึงช่วงเดิน ควรเก็บตัวอย่างจริงก่อนปรับระบบเตือน",clap:"ปรบมือมีแรงกระแทกซ้ำคล้ายค้อน การระบุชื่องานจากจังหวะอย่างเดียวจึงเสี่ยงผิด",sand:"การขัดผิวมีจังหวะคล้ายตอกค้อน แม้ไม่มีการกระแทกปลายจังหวะ",paint_mid:"มุมใกล้เกณฑ์อาจข้ามเส้นแบ่งเพราะสายรัดหมุนหรือมุมคาลิเบรตคลาดเคลื่อน"};
function draw(){
 const k=$("scene").value,s=d.scenes[k],f=s.frames[t];
 $("phase").textContent=(t<=10?"กำลังทำท่า":"หยุดทำท่าแล้ว "+(t-10)+" วินาที")+" · จำนวนครั้งจาก "+f.n+" รอบ ณ วินาทีที่ "+t;
 $("base").innerHTML=Object.entries(f.base).sort((a,b)=>b[1]-a[1]).map(([id,n])=>bar(words[id],n,f.n,["fall","impact","possible"].includes(id)?"#cb6727":"#2876af")).join("");
 $("tags").innerHTML=Object.entries(tags).map(([id,name])=>bar(name,f.badges[id]||0,f.n,["high","strike"].includes(id)?"#078569":"#8191a1")).join("");
 $("alert").hidden=!f.checks;
 $("alert").textContent="บอร์ดอยู่ในขั้นตรวจหรือแจ้งเตือนการล้ม "+f.checks+" รอบ ณ เวลานี้ ป้ายงานจะไม่แสดงระหว่างนั้น";
 $("example").textContent=examples[k]||(["cart","load","phone"].includes(k)?"ทั้งสามท่าใช้มุมแขนและจังหวะเดินเดียวกันเพื่อทดสอบข้อจำกัดของเซนเซอร์":"");
 for(const b of $("time").children) {b.classList.toggle("active",+b.value===t);b.setAttribute("aria-pressed",+b.value===t);}
}
for(let sec=2;sec<=14;sec+=2){let b=document.createElement("button");b.value=sec;b.textContent=sec+" วิ";b.onclick=()=>{t=sec;draw()};$("time").append(b)}
$("scene").onchange=draw;
for(const [id,dir] of [["next",1],["prev",-1]])$(id).onclick=()=>{$("scene").selectedIndex=($("scene").selectedIndex+dir+names.length)%names.length;draw()};
draw();
</script></html>
