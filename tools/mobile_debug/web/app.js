"use strict";
const $ = id => document.getElementById(id);
const sleep = ms => new Promise(r => setTimeout(r, ms));
const titles = {vision: "视觉调试", topics: "ROS 话题", control: "设备控制", logs: "运行日志"};
const state = {mode: "offline", gateway: false, connected: false, page: "vision", channel: "box",
  data: null, updated: 0, paused: false, selectedTopic: "", recordTopics: new Set(), params: [],
  frameUrl: null, frameBlob: null, frameKey: "", frames: [], generation: 0, busy: false};
let toastTimer;
function text(id, value) { $(id).textContent = value; }
function el(tag, cls, value) {
  const node = document.createElement(tag);
  if (cls) node.className = cls;
  if (value !== undefined) node.textContent = value;
  return node;
}
function button(label, fn, cls = "button") {
  const b = el("button", cls, label);
  b.type = "button";
  b.addEventListener("click", fn);
  return b;
}
function toast(value) {
  text("toast", value);
  $("toast").hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {$("toast").hidden = true;}, 4500);
}
function alive() { return state.mode === "demo" || (state.connected && Date.now() - state.updated < 4000); }
function navigate(page) {
  state.page = page;
  document.querySelectorAll(".page").forEach(n => n.classList.toggle("active", n.id === "page-" + page));
  document.querySelectorAll("[data-page]").forEach(n => n.classList.toggle("active", n.dataset.page === page));
  text("pageName", titles[page]);
  window.scrollTo({top: 0, behavior: "instant"});
  if (page === "topics") renderTopics();
  if (page === "control") renderControl();
  if (page === "logs") renderLogs();
}
async function api(path, data, timeout = 8000) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeout);
  try {
    const response = await fetch(path, {method: data === undefined ? "GET" : "POST",
      credentials: "same-origin", cache: "no-store",
      headers: data === undefined ? {} : {"Content-Type": "application/json"},
      body: data === undefined ? undefined : JSON.stringify(data), signal: controller.signal});
    if (!response.ok) {
      let message = await response.text();
      try { message = JSON.parse(message).error || message; } catch (_) {}
      const error = new Error(message || "请求失败");
      error.status = response.status;
      throw error;
    }
    return await response.json();
  } catch (error) {
    if (error.name === "AbortError") throw new Error("请求超时；操作结果不确定，请检查状态后再试");
    throw error;
  } finally { clearTimeout(timer); }
}
function clearFrame() {
  state.generation++;
  if (state.frameUrl) URL.revokeObjectURL(state.frameUrl);
  state.frameUrl = null;
  state.frameBlob = null;
  state.frameKey = "";
  state.frames = [];
  $("frame").removeAttribute("src");
  $("frame").hidden = true;
}
function selectChannel(channel) {
  state.channel = channel;
  clearFrame();
  document.querySelectorAll("[data-channel]").forEach(b => b.classList.toggle("selected", b.dataset.channel === channel));
  text("viewTitle", channel === "box" ? "塔体识别" : "球与 Logo");
  text("channelLabel", channel === "box" ? "塔体调试" : "球与 Logo");
  text("cameraCaption", channel === "box" ? "BOX / 塔基与塔顶" : "AUX / 球、Logo 与光学识别");
  render();
  if (state.mode === "demo") drawDemo();
}
function showConnection() {
  text("connectError", "");
  $("addressLabel").hidden = state.gateway;
  $("tokenLabel").hidden = !state.gateway;
  text("connectTitle", state.gateway ? "登录设备调试台" : "连接你的电脑");
  text("connectHint", state.gateway ? "输入电脑终端显示的连接码。连接码只用于本次会话。" : "手机与电脑连接同一个 Wi-Fi，在电脑启动调试服务。");
  text("submitConnect", state.gateway ? "连接" : "打开调试台");
  $("logout").hidden = !state.connected;
  $("connectDialog").showModal();
}
function showGuide() {
  if ($("connectDialog").open) $("connectDialog").close();
  $("guideDialog").showModal();
}
function demoData() {
  return {mode: "demo", domain: 21, profile: "示例 / b56-three", can_start: true, vision: false, recording: null,
    ros: {available: true, error: "", camera_active: false, nodes: ["/br/wrist"],
      topics: [
        {name: "/br/wrist/color/image_raw", types: ["sensor_msgs/msg/Image"], publishers: 1},
        {name: "/br/wrist/aligned_depth_to_color/image_raw", types: ["sensor_msgs/msg/Image"], publishers: 1},
        {name: "/br/diagnostics/box_pipeline_stats", types: ["diagnostic_msgs/msg/DiagnosticArray"], publishers: 1},
        {name: "/br/diagnostics/b54_aux_preview", types: ["diagnostic_msgs/msg/DiagnosticArray"], publishers: 1},
        {name: "/br/wrist/imu", types: ["sensor_msgs/msg/Imu"], publishers: 1}]},
    channels: [{id: "box", live: true, age: .1}, {id: "aux", live: true, age: .1}],
    metrics: {cpu: 24, memory: {used_gb: 7.2, total_gb: 32},
      gpu: {name: "演示 GPU", utilization: 38, used_mb: 3100, total_mb: 8192, temperature: 52}},
    logs: [{id: 1, time: "12:00:00", level: "info", message: "演示模式已开启。所有数值为示例，不会操作设备。"}]};
}
function enterDemo() {
  state.mode = "demo";
  state.connected = false;
  state.data = demoData();
  state.selectedTopic = "";
  state.recordTopics.clear();
  clearFrame();
  render();
  drawDemo();
}
function demoLog(message) {
  state.data.logs.push({id: Date.now(), time: new Date().toLocaleTimeString("zh-CN", {hour12: false}),
    level: "info", message: "[演示] " + message});
  state.data.logs = state.data.logs.slice(-100);
  renderLogs();
}
function drawDemo() {
  const c = $("demoCanvas"), x = c.getContext("2d");
  x.fillStyle = "#152329"; x.fillRect(0, 0, 1280, 800);
  const gradient = x.createLinearGradient(0, 0, 0, 800);
  gradient.addColorStop(0, "#26373d"); gradient.addColorStop(.65, "#1a2a31"); gradient.addColorStop(1, "#263f43");
  x.fillStyle = gradient; x.fillRect(0, 0, 1280, 800);
  x.strokeStyle = "#47616a44"; x.lineWidth = 1;
  for (let i = -500; i < 1800; i += 90) { x.beginPath(); x.moveTo(640+(i-640)*.3, 380); x.lineTo(i, 800); x.stroke(); }
  for (const y of [405, 445, 500, 575, 680, 790]) { x.beginPath(); x.moveTo(0, y); x.lineTo(1280, y); x.stroke(); }
  function polygon(points, fill, stroke = null) {
    x.beginPath(); points.forEach((p,i) => i ? x.lineTo(...p) : x.moveTo(...p)); x.closePath();
    if (fill) { x.fillStyle = fill; x.fill(); }
    if (stroke) { x.strokeStyle = stroke; x.lineWidth = 2; x.stroke(); }
  }
  function cube(cx, cy, w, h, color) {
    const depth = w*.28;
    polygon([[cx,cy],[cx+w,cy],[cx+w,cy+h],[cx,cy+h]],color);
    polygon([[cx,cy],[cx+depth,cy-depth*.65],[cx+w+depth,cy-depth*.65],[cx+w,cy]],color === "#3d7298" ? "#6b9bb5" : "#c87974");
    polygon([[cx+w,cy],[cx+w+depth,cy-depth*.65],[cx+w+depth,cy+h-depth*.65],[cx+w,cy+h]],color === "#3d7298" ? "#2b526e" : "#7c4749");
    for (const p of [[cx,cy],[cx+w,cy],[cx,cy+h],[cx+w,cy+h],[cx+depth,cy-depth*.65],[cx+w+depth,cy-depth*.65],[cx+w+depth,cy+h-depth*.65]]) {
      x.beginPath(); x.arc(p[0],p[1],4,0,Math.PI*2); x.fillStyle="#d6edb2"; x.fill();
    }
  }
  if (state.channel === "box") {
    x.fillStyle="#07111555"; x.beginPath(); x.ellipse(640,680,260,45,0,0,Math.PI*2); x.fill();
    cube(440,470,260,170,"#3d7298");
    cube(440,290,260,170,"#a85c5c");
    cube(495,165,150,115,"#3d7298");
    x.strokeStyle="#bde78b"; x.lineWidth=3; x.setLineDash([10,6]); x.strokeRect(414,120,390,550); x.setLineDash([]);
    x.fillStyle="#233b2e"; x.fillRect(414,83,390,37); x.fillStyle="#d5efb9"; x.font="20px monospace"; x.fillText("DEMO / TOWER GEOMETRY",430,109);
    x.strokeStyle="#d8e9ba99"; x.beginPath(); x.moveTo(800,350); x.lineTo(875,305); x.lineTo(1120,305); x.stroke();
    x.fillStyle="#c3d3d2"; x.font="21px sans-serif"; x.fillText("关键点与槽位示意",884,287);
  } else {
    const g=x.createRadialGradient(465,390,15,530,455,155); g.addColorStop(0,"#eef0d2");g.addColorStop(1,"#7a968c");
    x.fillStyle=g;x.beginPath();x.arc(510,450,135,0,Math.PI*2);x.fill();
    x.strokeStyle="#c1e694";x.lineWidth=3;x.strokeRect(359,300,302,300);
    x.fillStyle="#d6ecb9";x.font="24px monospace";x.fillText("DEMO / STONE",360,280);
    polygon([[805,365],[1085,390],[1068,560],[792,540]],"#c1c9bf","#a8cc92");
    x.fillStyle="#243c40";x.font="bold 54px sans-serif";x.fillText("MEIC",835,485);
    x.strokeStyle="#c1e694";x.strokeRect(775,345,325,235);x.fillStyle="#d6ecb9";x.font="24px monospace";x.fillText("DEMO / LOGO",780,325);
  }
  x.fillStyle="#c3d5cc";x.font="22px sans-serif";x.fillText("模拟示意画面 · 非实机",45,735);
  x.strokeStyle="#92adaf66";x.beginPath();x.moveTo(625,400);x.lineTo(655,400);x.moveTo(640,385);x.lineTo(640,415);x.stroke();
}
function render() {
  const ok = alive(), d = state.data, demo = state.mode === "demo";
  text("connection", demo ? "演示模式" : ok ? "已连接" : "未连接");
  text("connectButton", ok && !demo ? "连接设置" : "连接设备");
  text("bannerText", demo ? "演示模式 · 所有画面和数值均为示例，不会操作机器人" :
    ok ? "已连接电脑 · 画面与 ROS 数据独立更新" : state.gateway ? "网关可访问，尚未登录或连接已中断" : "未连接电脑 · 请启动本地网关后连接");
  $("banner").classList.toggle("error", !ok);
  $("demoButton").hidden = demo || ok;
  text("sessionTag", demo ? "DEMO" : ok ? "CONNECTED" : "OFFLINE");
  text("ros", ok && d?.ros ? (d.ros.available ? "可用" : "未加载") : "—");
  text("sessionNote", demo ? "当前全部数据为示例。" : ok ? (d.ros.error || "画面来源是电脑已绘制的 debug 窗口。") : "断线后禁用操作，过期状态不视为实时数据。");
  const m = ok ? d?.metrics : null;
  text("cpu", m?.cpu == null ? "—" : m.cpu+"%");
  text("memory", m?.memory ? m.memory.used_gb+" / "+m.memory.total_gb+" GB" : "—");
  text("gpu", m?.gpu ? m.gpu.utilization+"%" : "—");
  text("gpuName", m?.gpu?.name || "未取得 GPU 数据");
  text("temperature", m?.gpu ? m.gpu.temperature+" °C" : "—");
  text("vram", m?.gpu ? (m.gpu.used_mb/1024).toFixed(1)+" / "+(m.gpu.total_mb/1024).toFixed(1)+" GB" : "—");
  text("topicMetric", ok ? String(d?.ros?.topics?.length ?? 0) : "—");
  text("domain", ok ? "DOMAIN "+d.domain : "DOMAIN —");
  text("visionStatus", ok ? d.vision ? "网页托管" : d.ros?.camera_active ? "外部运行" : "未启动" : "—");
  text("hostState", demo ? "示例" : ok ? "电脑采样" : "等待数据");
  for (const [id,name] of [["rgb","/br/wrist/color/image_raw"],["diagnostics","/br/diagnostics/box_pipeline_stats"]]) {
    const t = ok ? d?.ros?.topics.find(t => t.name===name) : null;
    text(id, demo ? "示例" : t ? t.publishers+" 个发布者" : "—");
  }
  const channel = d?.channels?.find(c=>c.id===state.channel);
  $("demoCanvas").hidden = !demo;
  const fresh = ok && channel?.live;
  $("empty").hidden = demo || (fresh && !!state.frameUrl);
  $("frame").hidden = demo || !fresh || !state.frameUrl;
  text("emptyTitle", !ok ? "等待连接设备" : "等待调试画面");
  text("emptyText", !ok ? "登录电脑网关后显示真实数据。" : "安装画面适配并启动对应模块；画面超过 3 秒未更新会隐藏。");
  text("frameBadge", demo ? "DEMO · 示例画面" : state.paused ? "PAUSED · 已暂停" : fresh ? "LIVE · 画面更新中" : "NO SIGNAL");
  text("frameHint", demo ? "示意图 · 非实机" : state.paused ? "已暂停预览，电脑继续运行" : "电脑绘制结果 · 预览最高 10 FPS");
  text("frameAge", demo ? "DEMO" : fresh && channel.age != null ? "更新于 "+channel.age.toFixed(1)+"s 前" : "—");
  state.frames = state.frames.filter(t => Date.now()-t < 2000);
  text("fps", demo ? "示意图" : ok && !state.paused ? (state.frames.length/2).toFixed(1) : "—");
  $("screenshot").disabled = !(demo || (fresh && state.frameBlob));
  $("quickShot").disabled = $("screenshot").disabled;
  if (state.page === "topics") renderTopics();
  if (state.page === "control") renderControl();
  if (state.page === "logs") renderLogs();
}
function renderTopics() {
  const list=$("topicList"), query=$("topicSearch").value.trim().toLowerCase();
  const topics = alive() ? (state.data?.ros?.topics || []) : [];
  text("topicCount", topics.length+" 个");
  list.replaceChildren();
  const filtered=topics.filter(t=>(t.name+" "+t.types.join(" ")).toLowerCase().includes(query));
  if (!filtered.length) {list.append(el("div","placeholder",alive()?"没有匹配的话题":"连接设备后显示话题"));return;}
  for (const t of filtered) {
    const row=el("div","topic-row"), info=el("div"), actions=el("div","topic-actions");
    info.append(el("code","",t.name),el("small","",t.types.join(", ")+" · 发布者 "+t.publishers));
    actions.append(el("span","hz",t.hz==null?"— Hz":t.hz+" Hz"));
    actions.append(button(t.watching?"取消订阅":"订阅",()=>watch(t.name,!t.watching)));
    actions.append(button("查看消息",async()=>{await watch(t.name,true);state.selectedTopic=t.name;await sample();}));
    row.append(info,actions);list.append(row);
  }
}
async function watch(topic, enabled) {
  try {
    if (state.mode === "demo") {
      const t=state.data.ros.topics.find(t=>t.name===topic); t.watching=enabled;t.hz=enabled?30:null;
      if (!enabled && state.selectedTopic===topic) {state.selectedTopic="";text("messageBody","订阅已取消");}
      renderTopics();return;
    }
    if (!alive()) throw new Error("设备未连接");
    await api("/api/watch",{topic,enabled});
    if (!enabled && state.selectedTopic===topic) {state.selectedTopic="";text("messageBody","订阅已取消");}
    toast(enabled?"已订阅，等待消息":"订阅已取消");
  } catch(e) {toast(e.message);}
}
async function sample() {
  const name=state.selectedTopic;
  if (!name || !alive()) return;
  try {
    const v=state.mode==="demo"?{age:.1,message:{note:"演示消息，非实机",header:{frame_id:"demo_camera"},topic:name}}:
      await api("/api/sample?topic="+encodeURIComponent(name));
    if (name!==state.selectedTopic) return;
    text("messageTitle",name);text("sampleAge",v.age==null?"等待消息":v.age>3?"消息已过期":v.age.toFixed(1)+" 秒前");
    text("messageBody",v.message==null?"等待消息；请确认 QoS 和类型支持。":JSON.stringify(v.message,null,2));
  }catch(e){text("sampleAge","读取失败");}
}
let nodeSignature="",recordSignature="";
function renderControl() {
  const ok=alive(),d=state.data,demo=state.mode==="demo";
  text("profile",ok?d.profile:"—");
  $("startVision").disabled = !ok || state.busy || !d.can_start || d.vision || d.ros.camera_active;
  $("stopVision").disabled = !ok || state.busy || !d.vision;
  $("startRecord").disabled = !ok || state.busy || !d.can_start || !!d.recording;
  $("stopRecord").disabled = !ok || state.busy || !d.recording;
  $("loadParams").disabled = !ok || state.busy || !d?.ros?.available;
  text("moduleHint",demo?"演示操作不会发往机器人。":!ok?"请先连接设备。":d.vision?"本网页启动的视觉进程正在运行。":d.ros.camera_active?"检测到其他流程已在使用相机；本网页不会停止它。":"点击启动后，请根据真实画面与日志确认成功。");
  text("recordStatus",ok&&d.recording?"录制中":"未录制");
  text("recordPath",ok&&d.recording?d.recording.path:"保存到工作区 logs/mobile_bags/");
  const nodes=ok?(d.ros.nodes||[]):[],signature=JSON.stringify(nodes);
  if (signature!==nodeSignature) {
    nodeSignature=signature;const before=$("nodes").value;
    $("nodes").replaceChildren(new Option("选择相机节点",""),...nodes.map(n=>new Option(n,n)));
    if (nodes.includes(before)) $("nodes").value=before;
  }
  const topics=ok?(d.ros.topics||[]):[],rs=JSON.stringify(topics.map(t=>t.name));
  if (rs!==recordSignature) {
    recordSignature=rs;$("recordTopics").replaceChildren();
    const names=new Set(topics.map(t=>t.name));
    state.recordTopics=new Set([...state.recordTopics].filter(t=>names.has(t)));
    for (const t of topics) {
      const label=el("label"),input=el("input");input.type="checkbox";input.checked=state.recordTopics.has(t.name);
      input.addEventListener("change",()=>input.checked?state.recordTopics.add(t.name):state.recordTopics.delete(t.name));
      label.append(input,document.createTextNode(t.name));$("recordTopics").append(label);
    }
  }
  $("paramList").querySelectorAll("button,input,select").forEach(n=>{n.disabled=!ok||state.busy||n.dataset.readonly==="true";});
}
function renderLogs() {
  const query=$("logSearch").value.toLowerCase(),level=$("logLevel").value;
  const logs=state.data?.logs||[];$("logList").replaceChildren();
  const rows=logs.filter(v=>v.message.toLowerCase().includes(query)&&(level==="all"||level==="warn"&&v.level!=="info"||v.level===level));
  if (!rows.length) {$("logList").append(el("div","placeholder","暂无匹配日志"));return;}
  for (const v of rows) {
    const row=el("div","log-row "+v.level);
    row.append(el("time","",v.time),el("b","",v.level.toUpperCase()),el("span","",v.message));$("logList").append(row);
  }
}
async function mutate(path,body,simulate) {
  if (state.busy) return;
  if (!alive()) {toast("连接已中断，操作未发送");return;}
  state.busy=true;renderControl();
  try {
    if (state.mode==="demo") {simulate?.();demoLog("模拟操作："+body.action);toast("演示操作完成，未发送到设备");}
    else {const result=await api(path,body,20000);toast(result.message||"操作返回成功");}
  }catch(e){toast(e.message);}
  finally{state.busy=false;renderControl();}
}
async function loadParams() {
  const node=$("nodes").value;
  if (!node) {toast("请先选择相机节点");return;}
  try {
    if (!alive()) throw new Error("请先连接设备");
    const rows=state.mode==="demo"?[
      {name:"rgb_camera.exposure",type:2,value:120,read_only:false,description:"演示曝光"},
      {name:"rgb_camera.gain",type:2,value:64,read_only:false,description:"演示增益"},
      {name:"rgb_camera.enable_auto_exposure",type:1,value:true,read_only:false,description:"演示自动曝光"}
    ]:await api("/api/parameters?node="+encodeURIComponent(node));
    if (node!==$("nodes").value) return;
    $("paramList").className="";$("paramList").replaceChildren();
    if (!rows.length) {$("paramList").append(el("div","placeholder","该节点没有可用的曝光、增益或自动曝光参数。"));return;}
    for (const p of rows) {
      const row=el("div","param-row"),info=el("div"),edit=el("div");
      info.append(el("strong","",p.name),el("p","",(p.read_only?"只读 · ":"")+p.description));
      let input;
      if (p.type===1) {input=el("select");input.append(new Option("开启","true"),new Option("关闭","false"));input.value=String(p.value);}
      else {input=el("input");input.type="number";input.step=p.type===2?"1":"any";input.value=String(p.value);}
      input.dataset.readonly=String(p.read_only);input.disabled=p.read_only;
      const save=button("应用",async()=>{
        if (!alive()) {toast("连接已断开");return;}
        let value=p.type===1?input.value==="true":Number(input.value);
        if (p.type!==1 && (input.value.trim()===""||!Number.isFinite(value)||(p.type===2&&!Number.isInteger(value)))) {toast("请输入有效数值");return;}
        save.disabled=true;
        try {
          if (state.mode==="demo") {p.value=value;demoLog("相机参数 "+p.name+" = "+value);toast("演示修改完成");}
          else {
            const result=await api("/api/parameter",{node,name:p.name,value},20000);
            if (result.parameter) {input.value=String(result.parameter.value);toast("驱动返回成功，已读回："+result.parameter.value);}
            else toast("已提交，但未读回参数，请重新读取");
          }
        }catch(e){toast(e.message);}
        finally{save.disabled=!alive()||p.read_only;}
      });
      save.dataset.readonly=String(p.read_only);save.disabled=p.read_only;
      edit.append(input,save);row.append(info,edit);$("paramList").append(row);
    }
  }catch(e){toast(e.message);}
}
async function download(blob,name) {
  const url=URL.createObjectURL(blob),a=el("a");a.href=url;a.download=name;document.body.append(a);a.click();a.remove();
  setTimeout(()=>URL.revokeObjectURL(url),30000);
}
async function screenshot() {
  if (state.mode==="demo") {
    $("demoCanvas").toBlob(b=>{if(b)download(b,"nvwa-demo-"+state.channel+".png");});
  } else if (alive() && state.frameBlob && state.data?.channels.find(c=>c.id===state.channel)?.live) {
    await download(state.frameBlob,"nvwa-"+state.channel+"-"+new Date().toISOString().replace(/[:.]/g,"-")+".jpg");
  } else toast("没有可保存的新鲜画面");
}
async function frameLoop() {
  while (true) {
    if (state.mode==="live" && alive() && !state.paused && !document.hidden && state.page==="vision") {
      const channel=state.data?.channels.find(c=>c.id===state.channel);
      if (channel?.live) {
        const generation=state.generation, key=state.channel;
        const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),3000);
        try {
          const r=await fetch("/api/frame/"+key,{cache:"no-store",credentials:"same-origin",signal:controller.signal});
          if (!r.ok) throw new Error("frame unavailable");
          const stamp=r.headers.get("X-Frame-Id");
          const blob=await r.blob();
          if (generation===state.generation && alive() && !state.paused && stamp!==state.frameKey && state.mode==="live") {
            const previous=state.frameUrl;state.frameUrl=URL.createObjectURL(blob);
            state.frameBlob=blob;state.frameKey=stamp;
            $("frame").src=state.frameUrl;
            if(previous)URL.revokeObjectURL(previous);
            state.frames.push(Date.now());render();
          }
        }catch(e){/* The state channel controls staleness; never substitute demo frames. */}
        finally{clearTimeout(timer);}
      }
    }
    await sleep(1000/Number($("rate").value));
  }
}
async function pollLoop() {
  while(true) {
    if(state.mode==="live" && state.connected && !document.hidden) {
      try {
        const d=await api("/api/state");
        if(state.mode==="live") {state.data=d;state.updated=Date.now();state.connected=true;render();if(state.page==="topics")await sample();}
      }catch(e){
        if(e.status===401){state.connected=false;toast("连接已失效，请重新登录");clearFrame();}
        render();
      }
    }
    await sleep(1000);
  }
}
async function boot() {
  render();
  try {
    const h=await api("/api/health",undefined,3000);
    if(h.app==="nvwa-mobile-debug") {
      state.gateway=true;
      if(h.authenticated){state.mode="live";state.connected=true;state.data=await api("/api/state");state.updated=Date.now();}
    }
  }catch(e){state.gateway=false;}
  render();
  if (new URLSearchParams(location.search).get("demo")==="1") enterDemo();
  frameLoop();pollLoop();
}
document.querySelectorAll("[data-page]").forEach(n=>n.addEventListener("click",()=>navigate(n.dataset.page)));
document.querySelectorAll("[data-goto]").forEach(n=>n.addEventListener("click",()=>navigate(n.dataset.goto)));
document.querySelectorAll("[data-channel]").forEach(n=>n.addEventListener("click",()=>selectChannel(n.dataset.channel)));
document.querySelectorAll("[data-guide]").forEach(n=>n.addEventListener("click",showGuide));
document.querySelectorAll("[data-close]").forEach(n=>n.addEventListener("click",()=>$(n.dataset.close).close()));
$("connectButton").addEventListener("click",showConnection);
$("demoButton").addEventListener("click",enterDemo);
$("connectForm").addEventListener("submit",async e=>{
  e.preventDefault();text("connectError","");
  if(!state.gateway) {
    try {
      const u=new URL($("address").value);
      if(!["http:","https:"].includes(u.protocol)||u.username||u.password)throw new Error();
      location.assign(u.origin+"/");
    }catch(_){text("connectError","请输入完整地址，例如 http://192.168.1.50:8765");}
    return;
  }
  $("submitConnect").disabled=true;
  try {
    await api("/api/login",{token:$("token").value.trim()});$("token").value="";
    state.mode="live";state.connected=true;state.selectedTopic="";state.recordTopics.clear();clearFrame();
    state.data=await api("/api/state");state.updated=Date.now();
    $("connectDialog").close();render();toast("已连接电脑");
  }catch(e){text("connectError",e.message);}
  finally{$("submitConnect").disabled=false;}
});
$("logout").addEventListener("click",async()=>{
  try{await api("/api/logout",{});}catch(e){}
  state.mode="offline";state.connected=false;state.data=null;state.updated=0;clearFrame();
  $("connectDialog").close();render();
});
$("pause").addEventListener("click",()=>{state.paused=!state.paused;state.generation++;text("pause",state.paused?"▶":"Ⅱ");render();});
$("expand").addEventListener("click",()=>{$("cameraPanel").classList.toggle("expanded");document.body.classList.toggle("expanded-body");});
document.addEventListener("keydown",e=>{if(e.key==="Escape"){$("cameraPanel").classList.remove("expanded");document.body.classList.remove("expanded-body");}});
$("screenshot").addEventListener("click",screenshot);$("quickShot").addEventListener("click",screenshot);
$("topicSearch").addEventListener("input",renderTopics);
$("logSearch").addEventListener("input",renderLogs);$("logLevel").addEventListener("change",renderLogs);
$("startVision").addEventListener("click",()=>mutate("/api/module",{action:"start"},()=>{state.data.vision=true;}));
$("stopVision").addEventListener("click",()=>mutate("/api/module",{action:"stop"},()=>{state.data.vision=false;}));
$("startRecord").addEventListener("click",()=>{
  if(!state.recordTopics.size||state.recordTopics.size>8){toast("请选择 1–8 个话题");return;}
  mutate("/api/record",{action:"start",topics:[...state.recordTopics]},()=>{state.data.recording={path:"演示路径 · 不会生成文件"};});
});
$("stopRecord").addEventListener("click",()=>mutate("/api/record",{action:"stop"},()=>{state.data.recording=null;}));
$("loadParams").addEventListener("click",loadParams);
$("nodes").addEventListener("change",()=>{$("paramList").replaceChildren(el("div","placeholder","点击读取参数"));});
$("exportLogs").addEventListener("click",async()=>{
  if(state.mode==="demo"){download(new Blob([JSON.stringify(state.data.logs,null,2)],{type:"text/plain"}),"nvwa-demo.log");return;}
  if(!alive()){toast("请先连接设备");return;}
  try{
    const r=await fetch("/api/logs",{credentials:"same-origin",cache:"no-store"});
    if(!r.ok)throw new Error("日志下载失败");
    await download(await r.blob(),"nvwa-debug.log");
  }catch(e){toast(e.message);}
});
document.addEventListener("visibilitychange",()=>{if(document.hidden){state.generation++;}else{render();}});
setInterval(render,1000);
boot();
