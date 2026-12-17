#include "AppWebConfig.hpp"

#include "AppBridge.hpp"
#include "AppContext.hpp"
#include "AppNetwork.hpp"
#include "AppSettings.hpp"
#include "AppStorage.hpp"
#include "AppUi.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <memory>
#include <new>

extern "C" {
#include "esp_app_desc.h"
#include "esp_err.h"
#include "esp_http_server.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}

namespace wireless_serial {
namespace {

constexpr int kMaxMediaUploadBytes = 4 * 1024 * 1024;
constexpr std::size_t kConfigJsonCapacity = 16384U;

struct ScopedMediaUploadPause {
    ScopedMediaUploadPause() { g_mediaUploadActive = true; }
    ~ScopedMediaUploadPause() { g_mediaUploadActive = false; }
};

const char kConfigPage[] = R"html(<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>无线调试器</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#FFFFFF;color:#171717;font:14px/1.5 -apple-system,BlinkMacSystemFont,'Segoe UI','PingFang SC','Microsoft YaHei',sans-serif}
.wrap{max-width:920px;margin:0 auto;padding:16px}
header{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;padding-bottom:12px;border-bottom:1px solid #E5E5E5}
.title{display:flex;align-items:baseline;gap:10px;flex-wrap:wrap}
h1{margin:0;font-size:20px;font-weight:600;color:#171717}
.muted{color:#616161;font-size:12px}
.hdr-right{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
.badge{padding:2px 8px;border:1px solid #E5E5E5;border-radius:4px;font-size:12px;color:#171717;background:#FFFFFF}
.tabs{display:flex;gap:4px;border-bottom:1px solid #E5E5E5;margin:12px 0 16px;overflow-x:auto}
.tab{padding:8px 14px;border:0;border-bottom:2px solid transparent;background:#FFFFFF;color:#616161;cursor:pointer;font:inherit;font-weight:500;white-space:nowrap}
.tab.active{color:#171717;border-bottom-color:#171717}
.pane{display:none}.pane.active{display:block}
.sec{padding:14px 0;border-bottom:1px solid #E5E5E5}
.sec:last-child{border-bottom:0}
h2{margin:0 0 10px;font-size:15px;font-weight:600}
.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px}
@media(max-width:640px){.grid{grid-template-columns:1fr}.wrap{padding:12px}}
.field{display:flex;flex-direction:column;gap:4px}
label{font-size:12px;color:#616161}
input,select{width:100%;padding:7px 9px;border:1px solid #E5E5E5;border-radius:4px;background:#FFFFFF;color:#171717;font:inherit}
input:focus,select:focus{outline:1px solid #171717;border-color:#171717}
.row{display:flex;align-items:center;gap:8px;flex-wrap:wrap}
.chk{flex-direction:row;align-items:center;gap:8px;padding-top:6px}
.chk input{width:auto}
button{padding:7px 14px;border:1px solid #171717;border-radius:4px;background:#FFFFFF;color:#171717;font:inherit;cursor:pointer}
button.pri{background:#171717;color:#FFFFFF}
button:disabled{opacity:0.45;cursor:default}
.actions{display:flex;align-items:center;gap:10px;flex-wrap:wrap;margin-top:14px}
.kv{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:8px;padding:8px 0}
@media(max-width:640px){.kv{grid-template-columns:repeat(2,minmax(0,1fr))}}
.kv div{border-left:2px solid #E5E5E5;padding-left:8px}
.kv b{display:block;font-size:13px;word-break:break-all}
.preset{display:flex;align-items:center;justify-content:space-between;gap:8px;padding:8px 0;border-bottom:1px solid #E5E5E5;flex-wrap:wrap}
.preset:last-child{border-bottom:0}
details{margin-top:10px;border-top:1px solid #E5E5E5;padding-top:8px}
summary{cursor:pointer;color:#616161;font-size:13px}
progress{width:100%;height:8px;accent-color:#171717}
.mono{font-family:ui-monospace,Consolas,monospace;font-size:12px}
.msg{font-size:12px;color:#616161;min-height:18px}
</style></head><body><div class="wrap">
<header>
  <div class="title"><h1>无线调试器</h1><span class="muted" id="devModel">型号: ESP32-C5</span></div>
  <div class="hdr-right">
    <span class="badge" id="connBadge">连接中</span>
    <span class="mono" id="hdrIp">0.0.0.0</span>
    <button type="button" onclick="refreshAll()">刷新</button>
  </div>
</header>
<nav class="tabs">
  <button type="button" class="tab active" data-tab="net" onclick="showTab('net')">网络</button>
  <button type="button" class="tab" data-tab="uart" onclick="showTab('uart')">串口</button>
  <button type="button" class="tab" data-tab="can" onclick="showTab('can')">CAN</button>
  <button type="button" class="tab" data-tab="dev" onclick="showTab('dev')">设备</button>
</nav>

<section id="pane-net" class="pane active">
  <div class="sec">
    <h2>当前网络与 UDP 目标</h2>
    <div class="grid">
      <div class="field"><label>Wi-Fi 模式</label><select id="wifiMode" data-tab="net"><option value="0">关闭</option><option value="1">仅 AP</option><option value="2">AP+STA</option><option value="3">仅 STA</option></select></div>
      <div class="field"><label>频段偏好</label><select id="band" data-tab="net"><option value="5G">5 GHz</option><option value="2.4G">2.4 GHz</option></select></div>
      <div class="field"><label>当前 STA SSID</label><input id="ssid" data-tab="net" placeholder="路由器/热点名称"></div>
      <div class="field"><label>STA 密码 (留空不改)</label><div class="row"><input id="pass" data-tab="net" type="password" placeholder="8-63 字节"><button type="button" onclick="togglePass('pass')">显隐</button></div></div>
      <div class="field"><label>AP 名称</label><input id="apSsid" data-tab="net"></div>
      <div class="field"><label>本机 AP IP</label><input id="apIp" data-tab="net"></div>
      <div class="field"><label>UDP 电脑目标 IP</label><input id="udpIp" data-tab="net"></div>
      <div class="field"><label>UDP 端口 (本机 / 电脑 / CAN)</label><div class="row"><input id="udpLocal" data-tab="net" type="number"><input id="udpRemote" data-tab="net" type="number"><input id="udpCanPort" data-tab="net" type="number"></div></div>
    </div>
  </div>
  <div class="sec">
    <h2>手机镜像地址 (只读查看器可选)</h2>
    <div class="grid">
      <div class="field chk"><input id="phoneMirrorEnabled" data-tab="net" type="checkbox"><label for="phoneMirrorEnabled">启用手机镜像复制 (保留电脑目标，不改原始字节)</label></div>
      <div class="field"><label>手机镜像 IP</label><input id="phoneMirrorIp" data-tab="net" placeholder="如 192.168.137.100"></div>
    </div>
    <div class="actions">
      <button type="button" class="pri" onclick="saveTab('net')">保存网络</button>
      <button type="button" onclick="undoTab('net')">撤销修改</button>
      <span class="msg" id="msg-net"></span>
    </div>
  </div>
  <div class="sec">
    <h2>Wi-Fi 预设 (最多 5 组)</h2>
    <div class="kv">
      <div><span class="muted">当前 SSID</span><b id="wpActive">-</b></div>
      <div><span class="muted">当前 IP</span><b id="wpIp">-</b></div>
      <div><span class="muted">切换状态</span><b id="wpSwitch">空闲</b></div>
      <div><span class="muted">最近结果</span><b id="wpLast">-</b></div>
    </div>
    <div id="presetList"></div>
    <div class="grid" style="margin-top:10px">
      <div class="field"><label>槽位 (0-4)</label><select id="wpSlot"><option value="0">槽位 1</option><option value="1">槽位 2</option><option value="2">槽位 3</option><option value="3">槽位 4</option><option value="4">槽位 5</option></select></div>
      <div class="field"><label>SSID (1-31 字节)</label><input id="wpSsid" placeholder="输入网络名称"></div>
      <div class="field"><label>密码 (8-63 字节)</label><div class="row"><input id="wpPass" type="password" placeholder="提交后自动清空"><button type="button" onclick="togglePass('wpPass')">显隐</button></div></div>
      <div class="field" style="justify-content:flex-end"><div class="row"><button type="button" class="pri" onclick="savePreset()">保存预设</button><span class="msg" id="msg-wp"></span></div></div>
    </div>
  </div>
</section>

<section id="pane-uart" class="pane">
  <div class="sec">
    <h2>串口转发与格式</h2>
    <div class="grid">
      <div class="field"><label>串口通道</label><select id="uartChannel" data-tab="uart"><option value="0">UART1</option><option value="1">UART0</option><option value="2">双路</option></select></div>
      <div class="field"><label>波特率</label><input id="baud" data-tab="uart" type="number" min="1200" max="3000000"></div>
      <div class="field"><label>输出格式</label><select id="mode" data-tab="uart" onchange="syncUartUi()"><option value="RAW">RAW (原始透传)</option><option value="A55A">A55A (标准浮点帧)</option><option value="AUTO">AUTO (自动识别透传)</option><option value="TXT_A55A">TXT_A55A (文本转 A55A)</option><option value="BIN_A55A">BIN_A55A (定长二进制转 A55A)</option></select></div>
      <div class="field"><label>UDP 原始镜像端口</label><div class="row"><input id="rawMirror" data-tab="uart" type="checkbox" style="width:auto"><input id="udpRawMirrorPort" data-tab="uart" type="number"></div></div>
      <div class="field chk"><input id="strictPureData" data-tab="uart" type="checkbox"><label for="strictPureData">严格纯数据透传 (不注入文本解析)</label></div>
    </div>
  </div>
  <div class="sec" id="binJfSec">
    <h2>BIN_A55A 定长模板 (帧长自动校验，无需填冗余长度)</h2>
    <div class="grid">
      <div class="field"><label>总帧长 (1-64 字节)</label><input id="fixedFrameLen" data-tab="uart" type="number" min="1" max="64"></div>
      <div class="field"><label>通道数 (1-32)</label><input id="fixedChannels" data-tab="uart" type="number" min="1" max="32"></div>
      <div class="field"><label>数据类型</label><select id="fixedSampleType" data-tab="uart"><option value="0">Uint8</option><option value="1">Int8</option><option value="2">Uint16</option><option value="3">Int16</option><option value="4">Uint32</option><option value="5">Int32</option><option value="6">Float32</option></select></div>
      <div class="field chk"><input id="fixedBigEndian" data-tab="uart" type="checkbox"><label for="fixedBigEndian">大端序 (Big-Endian)</label></div>
      <div class="field"><label>定长帧头 HEX (0-4 字节)</label><input id="fixedSyncHex" data-tab="uart" placeholder="如 AA 55" oninput="syncUartUi()"></div>
      <div class="field"><label>定长帧尾 HEX (0-4 字节)</label><input id="fixedTailHex" data-tab="uart" placeholder="如 0D 0A" oninput="syncUartUi()"></div>
    </div>
    <div class="muted" id="binJfPreview" style="margin-top:6px"></div>
  </div>
  <div class="sec">
    <h2>自定义帧识别 (变长输入，默认关闭)</h2>
    <div class="grid">
      <div class="field chk"><input id="uartFrameEnabled" data-tab="uart" type="checkbox" onchange="syncUartUi()"><label for="uartFrameEnabled">启用自定义帧识别 (BIN_A55A 下自动禁用以防二次剥离)</label></div>
      <div class="field"><label>识别统计</label><div class="mono" id="uartFrameStats">帧数: 0 | 溢出: 0 | 最近: -</div></div>
      <div class="field"><label>帧头 HEX (1-16 字节，可空格分组)</label><input id="uartFrameHeadHex" data-tab="uart" placeholder="AA 55" oninput="syncUartUi()"></div>
      <div class="field"><label>帧尾 HEX (1-16 字节，可空格分组)</label><input id="uartFrameTailHex" data-tab="uart" placeholder="0D 0A" oninput="syncUartUi()"></div>
    </div>
    <div class="muted" id="uartFrameSample" style="margin-top:6px">完整帧样例: [AA 55] &lt;载荷&gt; [0D 0A]。注意: 若载荷内含相同帧尾请改用定长或转义，无边界数字串不可强拆。</div>
    <div class="actions">
      <button type="button" class="pri" onclick="saveTab('uart')">保存串口</button>
      <button type="button" onclick="undoTab('uart')">撤销修改</button>
      <span class="msg" id="msg-uart"></span>
    </div>
    <details><summary>低频工具: 串口 / UDP 发送测试</summary>
      <div class="row" style="margin-top:8px"><input id="uartTestTxt" placeholder="发送内容"><button type="button" onclick="sendUartTest(false)">串口文本</button><button type="button" onclick="sendUartTest(true)">串口HEX</button><button type="button" onclick="sendUdpTest()">UDP测试</button></div>
    </details>
  </div>
</section>

<section id="pane-can" class="pane">
  <div class="sec">
    <h2>CAN / CAN-FD 参数</h2>
    <div class="grid">
      <div class="field chk"><input id="canListenOnly" data-tab="can" type="checkbox"><label for="canListenOnly">只听模式 (Listen-Only，禁止总线发送)</label></div>
      <div class="field chk"><input id="canBinaryStream" data-tab="can" type="checkbox"><label for="canBinaryStream">RCAN 二进制流 (UDP 1343)</label></div>
      <div class="field chk"><input id="canFd" data-tab="can" type="checkbox"><label for="canFd">启用 CAN-FD</label></div>
      <div class="field chk"><input id="canBrs" data-tab="can" type="checkbox"><label for="canBrs">启用 BRS 加速</label></div>
      <div class="field"><label>仲裁波特率 (bps)</label><input id="canNom" data-tab="can" type="number" min="10000" max="1000000"></div>
      <div class="field"><label>数据波特率 (bps)</label><input id="canData" data-tab="can" type="number" min="10000" max="8000000"></div>
      <div class="field chk"><input id="canFilter" data-tab="can" type="checkbox"><label for="canFilter">启用硬件 ID 滤波 (关闭则全收)</label></div>
      <div class="field chk"><input id="canFilterExt" data-tab="can" type="checkbox"><label for="canFilterExt">扩展帧 29-bit ID</label></div>
      <div class="field"><label>滤波起始 ID (HEX)</label><input id="canFilterStart" data-tab="can" type="text" placeholder="0x100"></div>
      <div class="field"><label>滤波结束 ID (HEX)</label><input id="canFilterEnd" data-tab="can" type="text" placeholder="0x10F"></div>
    </div>
    <div class="kv">
      <div><span class="muted">RX 帧</span><b id="canRx">0</b></div>
      <div><span class="muted">TX 帧</span><b id="canTx">0</b></div>
      <div><span class="muted">总线错误</span><b id="canErr">0</b></div>
      <div><span class="muted">最近帧</span><b class="mono" id="canLast">-</b></div>
    </div>
    <div class="actions">
      <button type="button" class="pri" onclick="saveTab('can')">保存 CAN</button>
      <button type="button" onclick="undoTab('can')">撤销修改</button>
      <span class="msg" id="msg-can"></span>
    </div>
    <details><summary>低频工具: CAN 发送测试</summary>
      <div class="row" style="margin-top:8px"><input id="canTestId" placeholder="ID 如 123" style="max-width:120px"><input id="canTestData" placeholder="HEX 如 11 22 33 44"><button type="button" onclick="sendCanTest()">发送 CAN</button></div>
    </details>
  </div>
</section>

<section id="pane-dev" class="pane">
  <div class="sec">
    <h2>设备信息与固件更新</h2>
    <div class="kv">
      <div><span class="muted">项目 / 型号</span><b id="devProj">Wireless_Serial_Esp32c5</b></div>
      <div><span class="muted">运行 / 目标分区</span><b id="devPart">-</b></div>
      <div><span class="muted">版本</span><b id="devVer">-</b></div>
      <div><span class="muted">ELF 指纹</span><b class="mono" id="devSha">-</b></div>
    </div>
    <div class="row" style="margin-top:8px"><input id="otaFile" type="file" accept=".bin" style="max-width:340px"><button type="button" class="pri" onclick="uploadOta()">更新固件并重启</button><span class="msg" id="otaMsg">请选择 .bin 应用固件</span></div>
    <p style="margin:8px 0 0"><progress id="otaBar" max="100" value="0"></progress></p>
  </div>
  <div class="sec">
    <h2>小屏显示设置 (保留彩色主题)</h2>
    <div class="grid">
      <div class="field"><label>小屏主题</label><select id="theme" data-tab="dev"><option value="0">Sky</option><option value="1">Pearl</option><option value="2">Apricot</option><option value="3">Lilac</option><option value="4">Ocean</option><option value="5">Graphite</option><option value="6">Mint</option></select></div>
      <div class="field"><label>熄屏超时 (秒, 0=常亮)</label><input id="idleSec" data-tab="dev" type="number" min="0" max="120"></div>
      <div class="field"><label>亮度 (%)</label><input id="bright" data-tab="dev" type="number" min="1" max="100"></div>
      <div class="field"><label>动画速度 (%)</label><input id="anim" data-tab="dev" type="number" min="0" max="100"></div>
      <div class="field chk"><input id="bootMedia" data-tab="dev" type="checkbox"><label for="bootMedia">启用开机动画 / 图片</label></div>
    </div>
    <div class="actions">
      <button type="button" class="pri" onclick="saveTab('dev')">保存显示</button>
      <button type="button" onclick="undoTab('dev')">撤销修改</button>
      <span class="msg" id="msg-dev"></span>
    </div>
  </div>
  <div class="sec">
    <h2>开机动画 / 图片自动转码上传 (128×128)</h2>
    <div class="row" style="align-items:flex-start;gap:12px">
      <canvas id="mediaPrev" width="128" height="128" style="width:96px;height:96px;border-radius:10px;border:1px solid #d0d7e2;background:#0f172a;flex:none"></canvas>
      <div style="flex:1;min-width:210px">
        <div class="row" style="margin-top:0">
          <input id="mediaFile" type="file" accept="image/gif,image/jpeg,image/png,image/webp,image/bmp,.wsa,.bmp,.gif" style="max-width:300px" onchange="previewMedia()">
          <button type="button" class="pri" onclick="uploadMedia()">自动转码并上传到小屏</button>
        </div>
        <p style="margin:8px 0 4px"><progress id="mediaBar" max="100" value="0"></progress></p>
        <div class="msg" id="mediaMsg">支持任意 JPG / PNG / WebP / GIF（自动裁剪缩放至 128×128）</div>
      </div>
    </div>
    <details style="margin-top:10px"><summary>板载媒体文件管理 (SPIFFS)</summary>
      <div id="mediaList" class="muted" style="margin-top:8px">加载中...</div>
    </details>
  </div>
  <div class="sec">
    <h2>运行诊断</h2>
    <div class="kv">
      <div><span class="muted">物理串口 RX</span><b id="diagPhys">0</b></div>
      <div><span class="muted">转发包 / 字节</span><b id="diagUart">0</b></div>
      <div><span class="muted">帧同步丢弃 / 错误</span><b id="diagErr">0</b></div>
      <div><span class="muted">UI 帧率 / 堆空闲</span><b id="diagUi">-</b></div>
    </div>
    <div class="row"><button type="button" onclick="clearDiag()">清空诊断计数</button><span class="msg" id="msg-diag"></span></div>
  </div>
</section>
</div>
<script>
const $=id=>document.getElementById(id);
let snap=null, dirty={net:false,uart:false,can:false,dev:false};
const fields={
  net:['wifiMode','band','ssid','apSsid','apIp','udpIp','udpLocal','udpRemote','udpCanPort','phoneMirrorEnabled','phoneMirrorIp'],
  uart:['uartChannel','baud','mode','rawMirror','udpRawMirrorPort','strictPureData','fixedFrameLen','fixedChannels','fixedSampleType','fixedBigEndian','fixedSyncHex','fixedTailHex','uartFrameEnabled','uartFrameHeadHex','uartFrameTailHex'],
  can:['canListenOnly','canBinaryStream','canFd','canBrs','canNom','canData','canFilter','canFilterExt','canFilterStart','canFilterEnd'],
  dev:['theme','idleSec','bright','anim','bootMedia']
};
document.querySelectorAll('[data-tab]').forEach(el=>{
  el.addEventListener('input',()=>{dirty[el.dataset.tab]=true;});
  el.addEventListener('change',()=>{dirty[el.dataset.tab]=true;});
});
function showTab(t){
  document.querySelectorAll('.tab').forEach(b=>b.classList.toggle('active',b.dataset.tab===t));
  document.querySelectorAll('.pane').forEach(p=>p.classList.toggle('active',p.id==='pane-'+t));
}
function togglePass(id){const e=$(id);e.type=e.type==='password'?'text':'password';}
function hexBytesLen(s){const c=s.replace(/[^0-9a-fA-F]/g,'');return Math.floor(c.length/2);}
function fmtHex(s){const c=s.replace(/[^0-9a-fA-F]/g,'').toUpperCase();return (c.match(/.{1,2}/g)||[]).join(' ');}
function syncUartUi(){
  const m=$('mode').value, isBin=m==='BIN_A55A';
  $('binJfSec').style.opacity=isBin?'1':'0.6';
  const sl=hexBytesLen($('fixedSyncHex').value), tl=hexBytesLen($('fixedTailHex').value);
  const sz=[1,1,2,2,4,4,4][+$('fixedSampleType').value||0];
  const need=sl+tl+(+$('fixedChannels').value||0)*sz, fl=+$('fixedFrameLen').value||0;
  $('binJfPreview').textContent=`帧头 ${sl}B + 载荷 ${need-sl-tl}B + 帧尾 ${tl}B = ${need}B (目标帧长 ${fl}B ${need<=fl?'有效':'超出帧长'})`;
  const hh=fmtHex($('uartFrameHeadHex').value)||'AA 55', th=fmtHex($('uartFrameTailHex').value)||'0D 0A';
  $('uartFrameSample').textContent=`完整帧样例: [${hh}] <载荷> [${th}]。${isBin?'当前为 BIN_A55A 模式，外层自定义帧识别自动禁用以防二次剥离。':'注意: 若载荷内含相同帧尾请改用定长或转义，无边界数字串不可强拆。'}`;
}
function applySnap(a){
  snap=a;
  const setVal=(id,v)=>{const e=$(id);if(!e||document.activeElement===e)return;if(e.type==='checkbox')e.checked=!!v;else e.value=(v===undefined||v===null)?'':v;};
  if(!dirty.net){
    setVal('wifiMode',a.wifiMode);setVal('band',a.band);setVal('ssid',a.wifi&&a.wifi.ssid);
    setVal('apSsid',a.wifi&&a.wifi.apSsid);setVal('apIp',a.apIp);setVal('udpIp',a.udpRemoteIp);
    setVal('udpLocal',a.udpLocal);setVal('udpRemote',a.udpRemote);setVal('udpCanPort',a.udpCanPort);
    setVal('phoneMirrorEnabled',a.phoneMirrorEnabled);setVal('phoneMirrorIp',a.phoneMirrorIp);
  }
  if(!dirty.uart){
    setVal('uartChannel',a.uartChannel);setVal('baud',a.baud);setVal('mode',a.mode);
    setVal('rawMirror',a.rawMirror);setVal('udpRawMirrorPort',a.udpRawMirrorPort);setVal('strictPureData',a.strictPureData);
    if(a.uart){
      setVal('fixedFrameLen',a.uart.fixedFrameLen);setVal('fixedChannels',a.uart.fixedChannels);
      setVal('fixedSampleType',a.uart.fixedSampleType);setVal('fixedBigEndian',a.uart.fixedBigEndian);
      setVal('fixedSyncHex',a.uart.fixedSyncHex);setVal('fixedTailHex',a.uart.fixedTailHex);
      setVal('uartFrameEnabled',a.uart.frameEnabled);setVal('uartFrameHeadHex',a.uart.frameHeadHex);setVal('uartFrameTailHex',a.uart.frameTailHex);
    }
    syncUartUi();
  }
  if(!dirty.can&&a.can){
    setVal('canListenOnly',a.can.listenOnly);setVal('canBinaryStream',a.can.binaryStream);
    setVal('canFd',a.can.fd);setVal('canBrs',a.can.brs);setVal('canNom',a.can.nominal);setVal('canData',a.can.data);
    setVal('canFilter',!!a.can.filterEnabled);setVal('canFilterExt',!!a.can.filterExt);
    setVal('canFilterStart',a.can.filterStart||'0x100');setVal('canFilterEnd',a.can.filterEnd||'0x10F');
  }
  if(!dirty.dev){
    if(a.style){setVal('theme',a.style.theme);setVal('idleSec',a.style.idleSec);setVal('bright',a.style.brightness);setVal('anim',a.style.animation);}
    if(a.media)setVal('bootMedia',!!a.media.boot);
  }
  $('hdrIp').textContent=a.ip||'0.0.0.0';
  $('connBadge').textContent=a.staConnected?'STA 在线':(a.apStarted?'AP 就绪':'离线');
  if(a.uart)$('uartFrameStats').textContent=`帧数: ${a.uart.frameCount||0} | 溢出: ${a.uart.frameOverflows||0} | 最近: ${a.uart.frameLast||'-'}`;
  if(a.can){$('canRx').textContent=a.can.rx;$('canTx').textContent=a.can.tx;$('canErr').textContent=a.can.busErrors;$('canLast').textContent=a.can.last||'-';}
  if(a.uart){$('diagPhys').textContent=a.uart.physicalRxBytes;$('diagUart').textContent=`${a.uart.rxPackets}/${a.uart.rxBytes}`;$('diagErr').textContent=`${a.uart.syncDrops}/${a.uart.parseErrors}`;}
  if(a.ui)$('diagUi').textContent=`${a.ui.fps} FPS / ${a.ui.heapFree} B`;
  if(a.device)$('devProj').textContent=`${a.device.project} (ESP32-C5)`;
  if(a.ota)$('devPart').textContent=`${a.ota.run} -> ${a.ota.next}`;
  if(a.storage&&a.storage.files){
    $('mediaList').innerHTML=a.storage.files.map(f=>`<div class="row" style="padding:3px 0"><span class="mono">${f.name} (${f.bytes}B)</span><button type="button" onclick="selectMedia('${f.type}','${f.name}')">选用</button><button type="button" onclick="deleteMedia('${f.type}','${f.name}')">删除</button></div>`).join('')||'无文件';
  }
}
function undoTab(t){dirty[t]=false;if(snap)applySnap(snap);$('msg-'+t).textContent='已撤销未保存修改';}
async function saveTab(t){
  const p=new URLSearchParams();
  p.set('baud',$('baud').value||'115200');p.set('mode',$('mode').value||'RAW');
  if(t==='net'){
    p.set('wifiMode',$('wifiMode').value);p.set('band',$('band').value);
    if($('ssid').value)p.set('ssid',$('ssid').value);
    if($('pass').value)p.set('pass',$('pass').value);
    p.set('apSsid',$('apSsid').value);p.set('apIp',$('apIp').value);p.set('udpIp',$('udpIp').value);
    p.set('udpLocal',$('udpLocal').value);p.set('udpRemote',$('udpRemote').value);p.set('udpCanPort',$('udpCanPort').value);
    p.set('phoneMirrorEnabled',$('phoneMirrorEnabled').checked?'1':'0');p.set('phoneMirrorIp',$('phoneMirrorIp').value||'0.0.0.0');
  }else if(t==='uart'){
    p.set('uartChannel',$('uartChannel').value);p.set('rawMirror',$('rawMirror').checked?'1':'0');
    p.set('udpRawMirrorPort',$('udpRawMirrorPort').value);p.set('strictPureData',$('strictPureData').checked?'1':'0');
    p.set('fixedFrameLen',$('fixedFrameLen').value);p.set('fixedChannels',$('fixedChannels').value);
    p.set('fixedSampleType',$('fixedSampleType').value);p.set('fixedBigEndian',$('fixedBigEndian').checked?'1':'0');
    p.set('fixedSyncHex',$('fixedSyncHex').value);p.set('fixedTailHex',$('fixedTailHex').value);
    p.set('uartFrameEnabled',$('uartFrameEnabled').checked?'1':'0');
    p.set('uartFrameHeadHex',$('uartFrameHeadHex').value);p.set('uartFrameTailHex',$('uartFrameTailHex').value);
  }else if(t==='can'){
    p.set('canListenOnly',$('canListenOnly').checked?'1':'0');p.set('canBinaryStream',$('canBinaryStream').checked?'1':'0');
    p.set('canFd',$('canFd').checked?'1':'0');p.set('canBrs',$('canBrs').checked?'1':'0');
    p.set('canNom',$('canNom').value);p.set('canData',$('canData').value);
    p.set('canFilter',$('canFilter').checked?'1':'0');p.set('canFilterExt',$('canFilterExt').checked?'1':'0');
    p.set('canFilterStart',$('canFilterStart').value);p.set('canFilterEnd',$('canFilterEnd').value);
  }else if(t==='dev'){
    p.set('theme',$('theme').value);p.set('idleSec',$('idleSec').value);
    p.set('bright',$('bright').value);p.set('anim',$('anim').value);
    p.set('bootMedia',$('bootMedia').checked?'1':'0');
  }
  const r=await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:p.toString()});
  $('msg-'+t).textContent=r.ok?'已保存':('保存失败: '+await r.text());
  if(r.ok){if(t==='net')$('pass').value='';dirty[t]=false;await refreshAll();}
}
async function loadPresets(){
  const r=await fetch('/api/wifi/presets');if(!r.ok)return;const j=await r.json();
  $('wpActive').textContent=j.activeSsid||'-';$('wpIp').textContent=j.ip||'-';
  $('wpSwitch').textContent=j.switching?'正在切换':'空闲';$('wpLast').textContent=j.lastSwitch||'-';
  $('presetList').innerHTML=(j.presets||[]).map(p=>`<div class="preset"><span>槽位 ${p.slot+1}: <b>${p.used?p.ssid:'(空)'}</b></span><div class="row"><button type="button" ${p.used?'':'disabled'} onclick="switchPreset(${p.slot})">切换</button><button type="button" ${p.used?'':'disabled'} onclick="deletePreset(${p.slot},'${p.ssid}')">删除</button></div></div>`).join('');
}
async function savePreset(overwrite){
  const slot=$('wpSlot').value, ssid=$('wpSsid').value, pass=$('wpPass').value;
  const p=new URLSearchParams({action:'save',slot,ssid,pass,overwrite:overwrite?'1':'0'});
  const r=await fetch('/api/wifi/presets',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:p.toString()});
  if(r.status===409){const j=await r.json();if(j.needConfirm&&confirm('槽位已占用或名称重复，确认覆盖？'))return savePreset(true);$('msg-wp').textContent=j.error||'冲突';return;}
  $('msg-wp').textContent=r.ok?'预设已保存':await r.text();
  if(r.ok){$('wpPass').value='';await loadPresets();}
}
async function switchPreset(slot){
  const r=await fetch('/api/wifi/presets',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`action=switch&slot=${slot}`});
  $('msg-wp').textContent=r.ok?'已受理切换，等待连接结果...':await r.text();
  await loadPresets();
}
async function deletePreset(slot,ssid){
  if(!confirm(`确认删除槽位 ${slot+1} (${ssid})？`))return;
  const r=await fetch('/api/wifi/presets',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`action=delete&slot=${slot}`});
  $('msg-wp').textContent=r.ok?'已删除':await r.text();await loadPresets();
}
async function loadOta(){
  try{const r=await fetch('/api/ota/status');if(!r.ok)return;const s=await r.json();$('devVer').textContent=s.version||'-';$('devSha').textContent=(s.elfSha256||'-').slice(0,16);}catch{}
}
async function uploadOta(){
  const f=$('otaFile').files[0];if(!f||!confirm(`确认写入 ${f.name} 并重启？`))return;
  const xhr=new XMLHttpRequest();xhr.open('POST','/ota');xhr.setRequestHeader('Content-Type','application/octet-stream');xhr.setRequestHeader('X-OTA-Reboot','1');
  xhr.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.floor(e.loaded*100/e.total);$('otaBar').value=p;$('otaMsg').textContent=`上传 ${p}%`;}};
  xhr.onloadend=()=>{$('otaMsg').textContent=xhr.status===200?'校验通过，正在重启':(xhr.responseText||'更新失败');};
  xhr.send(f);
}
async function clearDiag(){const r=await fetch('/api/diag/reset',{method:'POST'});$('msg-diag').textContent=r.ok?'已清空':'失败';await refreshAll();}
async function sendUartTest(hex){const d=$('uartTestTxt').value;await fetch('/api/uart/send',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`data=${encodeURIComponent(d)}&mode=${hex?'hex':'text'}`});}
async function sendUdpTest(){await fetch('/api/udp/send',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`data=${encodeURIComponent($('uartTestTxt').value)}`});}
async function sendCanTest(){await fetch('/api/can/send',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`id=${encodeURIComponent($('canTestId').value)}&data=${encodeURIComponent($('canTestData').value)}`});}
async function selectMedia(k,n){await fetch('/api/media/select',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`type=${encodeURIComponent(k)}&name=${encodeURIComponent(n)}`});await refreshAll();}
async function deleteMedia(k,n){if(confirm('删除 '+n+'?')){await fetch('/api/media/delete',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:`type=${encodeURIComponent(k)}&name=${encodeURIComponent(n)}`});await refreshAll();}}
function drawCover128(ctx,src,sw,sh){
  ctx.fillStyle='#000';ctx.fillRect(0,0,128,128);
  const s=Math.max(128/sw,128/sh),dw=sw*s,dh=sh*s;
  ctx.drawImage(src,(128-dw)/2,(128-dh)/2,dw,dh);
}
function canvasToBmp24(ctx){
  const px=ctx.getImageData(0,0,128,128).data,row=384,hdr=54,out=new Uint8Array(hdr+row*128),dv=new DataView(out.buffer);
  out[0]=0x42;out[1]=0x4D;dv.setUint32(2,out.length,true);dv.setUint32(10,hdr,true);dv.setUint32(14,40,true);
  dv.setInt32(18,128,true);dv.setInt32(22,128,true);dv.setUint16(26,1,true);dv.setUint16(28,24,true);dv.setUint32(34,row*128,true);
  for(let y=0;y<128;y++){const sy=127-y;for(let x=0;x<128;x++){const si=(sy*128+x)*4,di=hdr+y*row+x*3;out[di]=px[si+2];out[di+1]=px[si+1];out[di+2]=px[si];}}
  return out;
}
function rgbaToRgb565Le(rgba){
  const out=new Uint8Array(32768);
  for(let i=0,j=0;i<rgba.length;i+=4,j+=2){const v=((rgba[i]&0xF8)<<8)|((rgba[i+1]&0xFC)<<3)|(rgba[i+2]>>3);out[j]=v&0xFF;out[j+1]=v>>8;}
  return out;
}
function encodeWsa(frames,delayMs){
  const out=new Uint8Array(16+frames.length*32768),dv=new DataView(out.buffer);
  dv.setUint32(0,0x31415357,true);dv.setUint16(4,128,true);dv.setUint16(6,128,true);
  dv.setUint16(8,frames.length,true);dv.setUint16(10,Math.max(40,Math.min(500,delayMs|0)),true);dv.setUint32(12,32768,true);
  frames.forEach((f,idx)=>out.set(f,16+idx*32768));
  return out;
}
function loadImageFromFile(f){
  return new Promise((res,rej)=>{const u=URL.createObjectURL(f),img=new Image();img.onload=()=>{URL.revokeObjectURL(u);res(img);};img.onerror=e=>{URL.revokeObjectURL(u);rej(e);};img.src=u;});
}
async function previewMedia(){
  const f=$('mediaFile').files[0];if(!f)return;
  const ctx=$('mediaPrev').getContext('2d');
  if(/\.wsa$/i.test(f.name)){ctx.fillStyle='#0f172a';ctx.fillRect(0,0,128,128);ctx.fillStyle='#93c5fd';ctx.font='14px sans-serif';ctx.fillText('WSA 动图',26,68);$('mediaMsg').textContent=`已选原生动图 ${f.name} (${f.size}B)`;return;}
  try{const img=await loadImageFromFile(f);drawCover128(ctx,img,img.naturalWidth||128,img.naturalHeight||128);$('mediaMsg').textContent=`预览就绪: ${f.name} -> 128×128`;}
  catch{$('mediaMsg').textContent='预览失败，请换一张图片或 GIF';}
}
function postMediaBinary(name,bytes){
  return new Promise((res,rej)=>{
    const xhr=new XMLHttpRequest();xhr.open('POST','/api/media');xhr.setRequestHeader('X-File-Name',encodeURIComponent(name));
    xhr.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.floor(e.loaded*100/e.total);$('mediaBar').value=p;$('mediaMsg').textContent=`上传 ${name} ${p}%`;}};
    xhr.onloadend=()=>{if(xhr.status===200)res(xhr.responseText);else rej(new Error(xhr.responseText||('HTTP '+xhr.status)));};
    xhr.onerror=()=>rej(new Error('网络中断'));
    xhr.send(bytes);
  });
}
async function uploadMedia(){
  const f=$('mediaFile').files[0];if(!f){$('mediaMsg').textContent='请先选择图片或 GIF';return;}
  $('mediaBar').value=0;
  const stem=(f.name.replace(/\.[^.]+$/,'').replace(/[^a-zA-Z0-9_-]/g,'_')||'media').slice(0,24);
  try{
    let outName=f.name, payload=null;
    if(/\.wsa$/i.test(f.name)||/\.bmp$/i.test(f.name)){
      payload=new Uint8Array(await f.arrayBuffer());
    }else if((f.type==='image/gif'||/\.gif$/i.test(f.name))&&('ImageDecoder' in window)){
      $('mediaMsg').textContent='正在解析 GIF 帧...';
      const dec=new ImageDecoder({data:await f.arrayBuffer(),type:'image/gif'});
      await dec.tracks.ready;
      const track=dec.tracks.selectedTrack, total=Math.max(1,track.frameCount||1), maxF=24, step=Math.max(1,Math.ceil(total/maxF));
      const ctx=$('mediaPrev').getContext('2d'), frames=[];let durSum=0;
      for(let i=0;i<total&&frames.length<maxF;i+=step){
        const r=await dec.decode({frameIndex:i});const vf=r.image;
        drawCover128(ctx,vf,vf.displayWidth||vf.codedWidth,vf.displayHeight||vf.codedHeight);
        frames.push(rgbaToRgb565Le(ctx.getImageData(0,0,128,128).data));
        durSum+=Math.max(40,Math.round((vf.duration||100000)/1000));
        vf.close();
      }
      const avgDelay=Math.round((durSum/frames.length)*step);
      payload=encodeWsa(frames,avgDelay);outName=stem+'.wsa';
      $('mediaMsg').textContent=`GIF 已转码为 ${frames.length} 帧 WSA (${payload.length}B)，上传中...`;
    }else{
      $('mediaMsg').textContent='正在裁剪缩放图片至 128×128...';
      const img=await loadImageFromFile(f), ctx=$('mediaPrev').getContext('2d');
      drawCover128(ctx,img,img.naturalWidth||128,img.naturalHeight||128);
      payload=canvasToBmp24(ctx);outName=stem+'.bmp';
    }
    const resp=await postMediaBinary(outName,payload);
    $('mediaBar').value=100;
    try{const j=JSON.parse(resp);$('mediaMsg').textContent=`上传成功: ${j.name} (${j.bytes}B)，小屏已切换`;}
    catch{$('mediaMsg').textContent='上传成功，小屏已切换';}
    await refreshAll();
  }catch(e){$('mediaMsg').textContent='上传失败: '+(e.message||e);}
}
async function refreshAll(){try{const r=await fetch('/api/config');if(r.ok)applySnap(await r.json());}catch{}$('connBadge').textContent=snap?($('connBadge').textContent):'离线';await loadPresets();await loadOta();}
refreshAll();setInterval(refreshAll,3000);
</script></body></html>)html";

bool isSupportedBaud(std::uint32_t baud)
{
    return baud >= 1200U && baud <= 3000000U;
}

bool isSupportedCanNominal(std::uint32_t bitrate)
{
    return bitrate >= 10000U && bitrate <= 1000000U;
}

bool isSupportedCanData(std::uint32_t bitrate)
{
    return bitrate >= 10000U && bitrate <= 8000000U;
}

bool isSupportedAnimationPercent(std::uint32_t value)
{
    return value <= 100U;
}

bool isSupportedBrightnessPercent(std::uint32_t value)
{
    return value >= 1U && value <= 100U;
}

bool parseUnsigned(const char *text, std::uint32_t *out)
{
    if ((text == nullptr) || (*text == '\0')) {
        return false;
    }
    std::uint32_t value = 0U;
    for (const char *p = text; *p != '\0'; ++p) {
        if (!std::isdigit(static_cast<unsigned char>(*p))) {
            return false;
        }
        const std::uint32_t digit = static_cast<std::uint32_t>(*p - '0');
        if (value > (UINT32_MAX - digit) / 10U) {
            return false;
        }
        value = (value * 10U) + digit;
    }
    if (out != nullptr) {
        *out = value;
    }
    return true;
}

bool parseHexCanId(const char *text, std::uint32_t *out)
{
    if ((text == nullptr) || (*text == '\0')) {
        return false;
    }
    const char *p = text;
    if ((p[0] == '0') && ((p[1] == 'x') || (p[1] == 'X'))) {
        p += 2;
    }
    if (*p == '\0') {
        return false;
    }
    std::uint32_t value = 0U;
    std::size_t digits = 0U;
    for (; *p != '\0'; ++p) {
        if (!std::isxdigit(static_cast<unsigned char>(*p))) {
            return false;
        }
        if (++digits > 8U) {
            return false;
        }
        const char ch = *p;
        std::uint32_t nib = 0U;
        if (ch >= '0' && ch <= '9') {
            nib = static_cast<std::uint32_t>(ch - '0');
        } else if (ch >= 'a' && ch <= 'f') {
            nib = static_cast<std::uint32_t>(10 + (ch - 'a'));
        } else {
            nib = static_cast<std::uint32_t>(10 + (ch - 'A'));
        }
        value = (value << 4U) | nib;
    }
    if (value > 0x1FFFFFFFU) {
        return false;
    }
    if (out != nullptr) {
        *out = value;
    }
    return true;
}

bool parseBool01(const char *text, bool *out)
{
    std::uint32_t value = 0U;
    if (!parseUnsigned(text, &value) || value > 1U) {
        return false;
    }
    if (out != nullptr) {
        *out = value != 0U;
    }
    return true;
}

const char *statusName(std::int32_t status)
{
    switch (static_cast<Status>(status)) {
    case Status::Ok:
        return "OK";
    case Status::Error:
        return "ERR";
    case Status::Param:
        return "PARAM";
    case Status::Timeout:
        return "TIMEOUT";
    case Status::Busy:
        return "BUSY";
    case Status::Unsupported:
        return "UNSUP";
    default:
        return "UNKNOWN";
    }
}

bool parseMode(const char *text, DataOutputMode *out)
{
    if (text == nullptr) {
        return false;
    }
    if (std::strcmp(text, "RAW") == 0 || std::strcmp(text, "raw") == 0) {
        if (out != nullptr) {
            *out = DataOutputMode::Raw;
        }
        return true;
    }
    if (std::strcmp(text, "A55A") == 0 || std::strcmp(text, "a55a") == 0) {
        if (out != nullptr) {
            *out = DataOutputMode::A55a;
        }
        return true;
    }
    if (std::strcmp(text, "TXT_A55A") == 0 || std::strcmp(text, "txt_a55a") == 0 ||
        std::strcmp(text, "TEXT_JF") == 0 || std::strcmp(text, "text_jf") == 0 || std::strcmp(text, "3") == 0) {
        if (out != nullptr) { *out = DataOutputMode::TextToA55a; }
        return true;
    }
    if (std::strcmp(text, "BIN_A55A") == 0 || std::strcmp(text, "bin_a55a") == 0 ||
        std::strcmp(text, "BIN_JF") == 0 || std::strcmp(text, "bin_jf") == 0 || std::strcmp(text, "4") == 0) {
        if (out != nullptr) { *out = DataOutputMode::FixedBinToA55a; }
        return true;
    }
    if (std::strcmp(text, "0") == 0) { if (out != nullptr) { *out = DataOutputMode::Raw; } return true; }
    if (std::strcmp(text, "1") == 0) { if (out != nullptr) { *out = DataOutputMode::A55a; } return true; }
    if (std::strcmp(text, "2") == 0) { if (out != nullptr) { *out = DataOutputMode::AutoDetect; } return true; }
    if (std::strcmp(text, "AUTO") == 0 || std::strcmp(text, "auto") == 0) {
        if (out != nullptr) {
            *out = DataOutputMode::AutoDetect;
        }
        return true;
    }
    return false;
}

bool parseUartChannel(const char *text, UartBridgeChannel *out)
{
    std::uint32_t value = 0U;
    if (!parseUnsigned(text, &value) || value > static_cast<std::uint32_t>(UartBridgeChannel::Both)) {
        return false;
    }
    if (out != nullptr) {
        *out = static_cast<UartBridgeChannel>(value);
    }
    return true;
}

bool parseBand(const char *text, WifiBand *out)
{
    if (text == nullptr) {
        return false;
    }
    if (std::strcmp(text, "5G") == 0 || std::strcmp(text, "5g") == 0) {
        if (out != nullptr) {
            *out = WifiBand::Ghz5;
        }
        return true;
    }
    if (std::strcmp(text, "2.4G") == 0 || std::strcmp(text, "2.4g") == 0 || std::strcmp(text, "2G") == 0 ||
        std::strcmp(text, "2g") == 0) {
        if (out != nullptr) {
            *out = WifiBand::Ghz2;
        }
        return true;
    }
    return false;
}

bool parseWifiMode(const char *text, WifiMode *out)
{
    std::uint32_t value = 0U;
    if (!parseUnsigned(text, &value) || value > static_cast<std::uint32_t>(WifiMode::Off)) {
        return false;
    }
    if (out != nullptr) {
        *out = static_cast<WifiMode>(value);
    }
    return true;
}

const char *bandValue(WifiBand band)
{
    return (band == WifiBand::Ghz5) ? "5G" : "2.4G";
}

std::uint8_t wifiModeValue(WifiMode mode)
{
    return static_cast<std::uint8_t>(mode);
}

const char *resetReasonName(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_UNKNOWN:
        return "unknown";
    case ESP_RST_POWERON:
        return "poweron";
    case ESP_RST_EXT:
        return "ext";
    case ESP_RST_SW:
        return "software";
    case ESP_RST_PANIC:
        return "panic";
    case ESP_RST_INT_WDT:
        return "int_wdt";
    case ESP_RST_TASK_WDT:
        return "task_wdt";
    case ESP_RST_WDT:
        return "wdt";
    case ESP_RST_DEEPSLEEP:
        return "deepsleep";
    case ESP_RST_BROWNOUT:
        return "brownout";
    case ESP_RST_SDIO:
        return "sdio";
    case ESP_RST_USB:
        return "usb";
    case ESP_RST_JTAG:
        return "jtag";
    default:
        return "other";
    }
}

const char *mediaName(std::uint8_t value)
{
    switch (value) {
    case 0U:
        return "Built-in GIF";
    case 1U:
        return "Built-in image";
    case 2U:
        return "Uploaded GIF";
    case 3U:
        return "Uploaded BMP";
    default:
        return "Unknown";
    }
}

void urlDecode(char *text)
{
    if (text == nullptr) {
        return;
    }
    char *out = text;
    for (char *in = text; *in != '\0'; ++in) {
        if (*in == '+') {
            *out++ = ' ';
        } else if (*in == '%' && std::isxdigit(static_cast<unsigned char>(in[1])) &&
                   std::isxdigit(static_cast<unsigned char>(in[2]))) {
            char hex[3] = {in[1], in[2], '\0'};
            *out++ = static_cast<char>(std::strtoul(hex, nullptr, 16));
            in += 2;
        } else {
            *out++ = *in;
        }
    }
    *out = '\0';
}

bool getFormValue(const char *body, const char *key, char *out, std::size_t outSize)
{
    if (body == nullptr || key == nullptr || out == nullptr || outSize == 0U) {
        return false;
    }
    const std::size_t keyLen = std::strlen(key);
    const char *cursor = body;
    while (*cursor != '\0') {
        if (std::strncmp(cursor, key, keyLen) == 0 && cursor[keyLen] == '=') {
            const char *value = cursor + keyLen + 1U;
            const char *end = std::strchr(value, '&');
            const std::size_t len = std::min<std::size_t>(end != nullptr ? static_cast<std::size_t>(end - value)
                                                                          : std::strlen(value),
                                                          outSize - 1U);
            std::memcpy(out, value, len);
            out[len] = '\0';
            urlDecode(out);
            return true;
        }
        cursor = std::strchr(cursor, '&');
        if (cursor == nullptr) {
            break;
        }
        ++cursor;
    }
    return false;
}

bool parseIp(const char *text, std::uint8_t (&ip)[4])
{
    if (text == nullptr) {
        return false;
    }
    unsigned values[4]{};
    char tail = '\0';
    if (std::sscanf(text, "%u.%u.%u.%u%c", &values[0], &values[1], &values[2], &values[3], &tail) != 4) {
        return false;
    }
    for (std::size_t i = 0; i < 4U; ++i) {
        if (values[i] > 255U) {
            return false;
        }
        ip[i] = static_cast<std::uint8_t>(values[i]);
    }
    return true;
}

bool ipTextToGateway(const char *text, char *out, std::size_t outSize)
{
    if ((text == nullptr) || (out == nullptr) || (outSize == 0U)) {
        return false;
    }
    std::uint8_t ip[4]{};
    if (!parseIp(text, ip) || ip[0] == 0U) {
        return false;
    }
    std::snprintf(out,
                  outSize,
                  "%u.%u.%u.1",
                  static_cast<unsigned>(ip[0]),
                  static_cast<unsigned>(ip[1]),
                  static_cast<unsigned>(ip[2]));
    return true;
}

int hexNibble(char ch)
{
    const auto c = static_cast<unsigned char>(ch);
    if (c >= '0' && c <= '9') {
        return static_cast<int>(c - '0');
    }
    if (c >= 'a' && c <= 'f') {
        return static_cast<int>(10U + c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return static_cast<int>(10U + c - 'A');
    }
    return -1;
}

bool parseHexBytes(const char *text, std::uint8_t *out, std::size_t outSize, std::size_t &outLen)
{
    if (text == nullptr || out == nullptr || outSize == 0U) {
        return false;
    }
    outLen = 0U;
    bool haveHighNibble = false;
    int highNibble = 0;
    for (const char *p = text; *p != '\0'; ++p) {
        const char ch = *p;
        if (std::isspace(static_cast<unsigned char>(ch)) || ch == ',' || ch == ':' || ch == '-' || ch == '_') {
            continue;
        }
        const int value = hexNibble(ch);
        if (value < 0) {
            return false;
        }
        if (!haveHighNibble) {
            highNibble = value;
            haveHighNibble = true;
            continue;
        }
        if (outLen >= outSize) {
            return false;
        }
        out[outLen++] = static_cast<std::uint8_t>((highNibble << 4) | value);
        haveHighNibble = false;
    }
    return !haveHighNibble && outLen > 0U;
}

bool parseOptionalHexBytes(const char *text, std::uint8_t *out, std::size_t maxLen, std::uint8_t *outLen)
{
    if (text == nullptr || out == nullptr || outLen == nullptr || maxLen == 0U) {
        return false;
    }
    const char *p = text;
    if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
        p += 2;
    }
    if (*p == '\0') {
        *outLen = 0U;
        std::memset(out, 0, maxLen);
        return true;
    }
    std::uint8_t tmp[8]{};
    std::size_t len = 0U;
    if (!parseHexBytes(p, tmp, std::min<std::size_t>(maxLen, sizeof(tmp)), len)) {
        return false;
    }
    std::memset(out, 0, maxLen);
    std::memcpy(out, tmp, len);
    *outLen = static_cast<std::uint8_t>(len);
    return true;
}

void formatHexBytes(const std::uint8_t *bytes, std::uint8_t len, char *out, std::size_t outSize)
{
    if (out == nullptr || outSize == 0U) {
        return;
    }
    out[0] = '\0';
    if (bytes == nullptr || len == 0U) {
        return;
    }
    std::size_t used = 0U;
    for (std::uint8_t i = 0U; i < len && (used + 2U) < outSize; ++i) {
        const int n = std::snprintf(out + used, outSize - used, "%02X", static_cast<unsigned>(bytes[i]));
        if (n <= 0) {
            break;
        }
        used += static_cast<std::size_t>(n);
    }
}

void jsonEscape(const char *input, char *out, std::size_t outSize)
{
    if ((out == nullptr) || (outSize == 0U)) {
        return;
    }
    out[0] = '\0';
    if (input == nullptr) {
        return;
    }
    std::size_t used = 0U;
    for (const char *p = input; *p != '\0' && (used + 1U) < outSize; ++p) {
        const char c = *p;
        if ((c == '\\' || c == '"') && (used + 2U) < outSize) {
            out[used++] = '\\';
            out[used++] = c;
        } else if (static_cast<unsigned char>(c) >= 0x20U) {
            out[used++] = c;
        }
    }
    out[used] = '\0';
}

void buildMediaFilesJson(const AppSettings &settings, char *out, std::size_t outSize)
{
    if (out == nullptr || outSize == 0U) {
        return;
    }
    out[0] = '\0';
    MediaFileInfo files[kMaxMediaFiles]{};
    std::size_t count = 0U;
    if (!listMediaFiles(files, std::size(files), count)) {
        std::snprintf(out, outSize, "[]");
        return;
    }
    std::size_t used = 0U;
    auto append = [&](const char *text) {
        if (text == nullptr || used >= outSize) {
            return;
        }
        const int written = std::snprintf(out + used, outSize - used, "%s", text);
        if (written > 0) {
            used = std::min<std::size_t>(outSize - 1U, used + static_cast<std::size_t>(written));
        }
    };
    append("[");
    for (std::size_t i = 0U; i < count; ++i) {
        char nameJson[64]{};
        char item[160]{};
        const bool gif = files[i].kind == MediaFileKind::Gif;
        const bool active = gif ? (std::strcmp(files[i].name, settings.viewMediaGifFile) == 0)
                                : (std::strcmp(files[i].name, settings.viewMediaBmpFile) == 0);
        jsonEscape(files[i].name, nameJson, sizeof(nameJson));
        std::snprintf(item,
                      sizeof(item),
                      "%s{\"name\":\"%s\",\"type\":\"%s\",\"bytes\":%lu,\"active\":%s}",
                      (i == 0U) ? "" : ",",
                      nameJson,
                      gif ? "gif" : "bmp",
                      static_cast<unsigned long>(files[i].bytes),
                      active ? "true" : "false");
        append(item);
    }
    append("]");
}

esp_err_t sendChunkedText(httpd_req_t *req, const char *text, const char *contentType)
{
    if (req == nullptr || text == nullptr || contentType == nullptr) {
        return ESP_FAIL;
    }
    constexpr std::size_t kChunkBytes = 768U;
    httpd_resp_set_type(req, contentType);
    httpd_resp_set_hdr(req, "Connection", "close");
    const char *cursor = text;
    std::size_t remaining = std::strlen(text);
    while (remaining > 0U) {
        const std::size_t bytes = std::min<std::size_t>(remaining, kChunkBytes);
        const esp_err_t err = httpd_resp_send_chunk(req, cursor, bytes);
        if (err != ESP_OK) {
            return err;
        }
        cursor += bytes;
        remaining -= bytes;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return httpd_resp_send_chunk(req, nullptr, 0);
}

esp_err_t configPageHandler(httpd_req_t *req)
{
    return sendChunkedText(req, kConfigPage, "text/html; charset=utf-8");
}

esp_err_t getConfigHandler(httpd_req_t *req)
{
    const auto state = copyAppState();
    std::unique_ptr<char[]> body(new (std::nothrow) char[kConfigJsonCapacity]());
    if (!body) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no config buffer");
        return ESP_FAIL;
    }
    char udpIp[16]{};
    char apIp[16]{};
    char phoneIp[16]{};
    formatIp(state.settings.udpRemoteIp, udpIp, sizeof(udpIp));
    formatIp(state.settings.apIp, apIp, sizeof(apIp));
    formatIp(state.settings.phoneMirrorIp, phoneIp, sizeof(phoneIp));
    std::size_t storageTotal = 0U;
    std::size_t storageUsed = 0U;
    const bool storageOk = mediaStorageInfo(storageTotal, storageUsed);
    std::size_t gifBytes = 0U;
    std::size_t bmpBytes = 0U;
    const bool gifExists = mediaFileSize(state.settings.viewMediaGifFile, gifBytes);
    const bool bmpExists = mediaFileSize(state.settings.viewMediaBmpFile, bmpBytes);
    char ssidJson[72]{};
    char apSsidJson[72]{};
    char mediaGifFileJson[64]{};
    char mediaBmpFileJson[64]{};
    char viewMediaGifFileJson[64]{};
    char viewMediaBmpFileJson[64]{};
    char bootMediaGifFileJson[64]{};
    char bootMediaBmpFileJson[64]{};
    char lastUartJson[144]{};
    char lastUartTextJson[144]{};
    char lastUartTextTypeJson[32]{};
    char g431CanBusJson[24]{};
    char g431CanFilterJson[16]{};
    char g431CanLastFlagsJson[12]{};
    char g431CanLastDataJson[128]{};
    char lastCanJson[144]{};
    char otaRunJson[32]{};
    char otaNextJson[32]{};
    char otaMessageJson[160]{};
    char projectJson[48]{};
    char fwJson[40]{};
    char idfJson[48]{};
    char buildJson[48]{};
    jsonEscape(state.settings.wifiSsid, ssidJson, sizeof(ssidJson));
    jsonEscape(state.settings.apSsid, apSsidJson, sizeof(apSsidJson));
    jsonEscape(state.settings.mediaGifFile, mediaGifFileJson, sizeof(mediaGifFileJson));
    jsonEscape(state.settings.mediaBmpFile, mediaBmpFileJson, sizeof(mediaBmpFileJson));
    jsonEscape(state.settings.viewMediaGifFile, viewMediaGifFileJson, sizeof(viewMediaGifFileJson));
    jsonEscape(state.settings.viewMediaBmpFile, viewMediaBmpFileJson, sizeof(viewMediaBmpFileJson));
    jsonEscape(state.settings.bootMediaGifFile, bootMediaGifFileJson, sizeof(bootMediaGifFileJson));
    jsonEscape(state.settings.bootMediaBmpFile, bootMediaBmpFileJson, sizeof(bootMediaBmpFileJson));
    std::unique_ptr<char[]> mediaFilesJson(new (std::nothrow) char[2600]());
    if (!mediaFilesJson) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no media list buffer");
        return ESP_FAIL;
    }
    buildMediaFilesJson(state.settings, mediaFilesJson.get(), 2600U);
    const OtaStatus ota = g_ota.status();
    const esp_app_desc_t *appDesc = esp_app_get_description();
    const esp_reset_reason_t resetReason = esp_reset_reason();
    const std::uint32_t uptimeSec = static_cast<std::uint32_t>(esp_timer_get_time() / 1000000LL);
    const std::uint32_t nowTick = xTaskGetTickCount();
    const std::uint32_t uartLastAgeMs = (state.lastUartTick == 0U) ? 0U : ((nowTick - state.lastUartTick) * portTICK_PERIOD_MS);
    const std::uint32_t canLastAgeMs = (state.lastCanTick == 0U) ? 0U : ((nowTick - state.lastCanTick) * portTICK_PERIOD_MS);
    char buildText[40]{};
    if (appDesc != nullptr) {
        std::snprintf(buildText, sizeof(buildText), "%s %s", appDesc->date, appDesc->time);
    }
    jsonEscape((appDesc != nullptr && appDesc->project_name[0] != '\0') ? appDesc->project_name : "Wireless_Serial_Esp32c5",
               projectJson,
               sizeof(projectJson));
    jsonEscape((appDesc != nullptr && appDesc->version[0] != '\0') ? appDesc->version : "1.0.0", fwJson, sizeof(fwJson));
    jsonEscape((appDesc != nullptr && appDesc->idf_ver[0] != '\0') ? appDesc->idf_ver : "IDF", idfJson, sizeof(idfJson));
    jsonEscape(buildText[0] != '\0' ? buildText : "unknown", buildJson, sizeof(buildJson));
    jsonEscape(state.lastUart, lastUartJson, sizeof(lastUartJson));
    jsonEscape(state.lastUartText, lastUartTextJson, sizeof(lastUartTextJson));
    jsonEscape(state.lastUartTextType, lastUartTextTypeJson, sizeof(lastUartTextTypeJson));
    jsonEscape(state.uartG431CanBus, g431CanBusJson, sizeof(g431CanBusJson));
    jsonEscape(state.uartG431CanFilter, g431CanFilterJson, sizeof(g431CanFilterJson));
    jsonEscape(state.uartG431CanLastFlags, g431CanLastFlagsJson, sizeof(g431CanLastFlagsJson));
    jsonEscape(state.uartG431CanLastData, g431CanLastDataJson, sizeof(g431CanLastDataJson));
    jsonEscape(state.lastCan, lastCanJson, sizeof(lastCanJson));
    jsonEscape(ota.runningPartition, otaRunJson, sizeof(otaRunJson));
    jsonEscape(ota.updatePartition, otaNextJson, sizeof(otaNextJson));
    jsonEscape(ota.message, otaMessageJson, sizeof(otaMessageJson));
    char canCap[8]{};
    char canLastDataJson[3U * 64U + 1U]{};
    int canLastDataUsed = 0;
    for (std::uint8_t i = 0U; i < state.canLastPayloadBytes && i < state.canLastData.size(); ++i) {
        canLastDataUsed += std::snprintf(canLastDataJson + canLastDataUsed,
                                         sizeof(canLastDataJson) - static_cast<std::size_t>(canLastDataUsed),
                                         "%s%02X",
                                         (i == 0U) ? "" : " ",
                                         static_cast<unsigned>(state.canLastData[i]));
        if (canLastDataUsed < 0 || static_cast<std::size_t>(canLastDataUsed) >= sizeof(canLastDataJson)) {
            break;
        }
    }
    std::snprintf(canCap,
                  sizeof(canCap),
                  "%c%c%c",
                  (state.canFeatures & BSP_CAN_FEATURE_CLASSIC) != 0U ? 'C' : '-',
                  (state.canFeatures & BSP_CAN_FEATURE_CAN_FD) != 0U ? 'F' : '-',
                  (state.canFeatures & BSP_CAN_FEATURE_BITRATE_SWITCH) != 0U ? 'B' : '-');
    const std::uint32_t canRxClassicFrames =
        (state.canRxFrames >= state.canRxFdFrames) ? (state.canRxFrames - state.canRxFdFrames) : 0U;
    const std::uint32_t canTxClassicFrames =
        (state.canTxFrames >= state.canTxFdFrames) ? (state.canTxFrames - state.canTxFdFrames) : 0U;
    char fixedSyncHex[12]{};
    char fixedTailHex[12]{};
    char uartFrameHeadHex[40]{};
    char uartFrameTailHex[40]{};
    char uartFrameLastJson[128]{};
    char wifiLastSwitchJson[128]{};
    formatHexBytes(state.settings.fixedSyncBytes, state.settings.fixedSyncLen <= 4U ? state.settings.fixedSyncLen : 4U, fixedSyncHex, sizeof(fixedSyncHex));
    formatHexBytes(state.settings.fixedTailBytes, state.settings.fixedTailLen <= 4U ? state.settings.fixedTailLen : 4U, fixedTailHex, sizeof(fixedTailHex));
    formatHexBytes(state.settings.uartFrame.headBytes, state.settings.uartFrame.headLen <= 16U ? state.settings.uartFrame.headLen : 16U, uartFrameHeadHex, sizeof(uartFrameHeadHex));
    formatHexBytes(state.settings.uartFrame.tailBytes, state.settings.uartFrame.tailLen <= 16U ? state.settings.uartFrame.tailLen : 16U, uartFrameTailHex, sizeof(uartFrameTailHex));
    jsonEscape(state.lastUartFrame, uartFrameLastJson, sizeof(uartFrameLastJson));
    jsonEscape(state.wifiLastSwitch, wifiLastSwitchJson, sizeof(wifiLastSwitchJson));
    const UiDiagSnapshot diag = uiDiagSnapshot();
    const int written = std::snprintf(body.get(),
                                      kConfigJsonCapacity,
                                      "{\"wifiMode\":%u,\"band\":\"%s\",\"wifi\":{\"ssid\":\"%s\",\"apSsid\":\"%s\",\"passwordSet\":%s},\"baud\":%lu,\"mode\":\"%s\",\"uartChannel\":%u,\"uartChannelName\":\"%s\",\"ip\":\"%s\",\"apStarted\":%s,\"staConnected\":%s,\"apClients\":%d,"
                                      "\"udpRemoteIp\":\"%s\",\"apIp\":\"%s\",\"phoneMirrorEnabled\":%s,\"phoneMirrorIp\":\"%s\",\"wifiSwitching\":%s,\"wifiLastSwitch\":\"%s\",\"udpLocal\":%d,\"udpRemote\":%d,\"udpCanPort\":%u,\"udpRawMirrorPort\":%u,\"rawMirror\":%s,\"strictPureData\":%s,"
                                      "\"udpRawErrors\":%lu,\"udpQueueDrops\":%lu,\"udpSendRetries\":%lu,"
                                      "\"uartRx\":%lu,\"uartTx\":%lu,\"lastUart\":\"%s\","
                                      "\"uart\":{\"physicalRxBytes\":%lu,\"physicalRx1\":%lu,\"physicalRx2\":%lu,\"fixedFrameLen\":%u,\"fixedSampleType\":%u,\"fixedChannels\":%u,\"fixedBigEndian\":%s,\"fixedSyncLen\":%u,\"fixedSyncHex\":\"%s\",\"fixedTailLen\":%u,\"fixedTailHex\":\"%s\",\"frameEnabled\":%s,\"frameHeadLen\":%u,\"frameHeadHex\":\"%s\",\"frameTailLen\":%u,\"frameTailHex\":\"%s\",\"frameCount\":%lu,\"frameOverflows\":%lu,\"frameLast\":\"%s\",\"rxBytes\":%lu,\"txBytes\":%lu,\"rxPackets\":%lu,\"txPackets\":%lu,\"stm32\":%lu,\"stm32Valid\":%s,\"stm32Phase\":{\"a\":%lu,\"b\":%lu,\"c\":%lu},\"a55a\":%lu,\"raw\":%lu,\"text\":%lu,\"g431Status\":%lu,\"g431Can\":%lu,\"textType\":\"%s\",\"textLast\":\"%s\",\"g431CanStatus\":{\"valid\":%s,\"rx\":%lu,\"tx\":%lu,\"err\":%lu,\"rxBytes\":%lu,\"txBytes\":%lu,\"rxFd\":%lu,\"txFd\":%lu,\"bus\":\"%s\",\"lastId\":%lu,\"lastIdHex\":\"0x%03lX\",\"lastDlc\":%u,\"lastLen\":%u,\"lastFlags\":\"%s\",\"lastData\":\"%s\",\"filter\":\"%s\",\"filterStart\":%lu,\"filterEnd\":%lu,\"filterExt\":%s,\"hwFilter\":%s,\"filterDrops\":%lu,\"filterLastId\":%lu,\"filterLastLen\":%u,\"txQueue\":%lu,\"txQueueDrops\":%lu},\"syncDrops\":%lu,\"parseErrors\":%lu,\"readErrors\":%lu,\"readErrors1\":%lu,\"readErrors2\":%lu,\"writeErrors\":%lu,\"hwFrame\":%lu,\"hwParity\":%lu,\"hwOverflow\":%lu,\"hwBufferFull\":%lu,\"initStatus\":%ld,\"initStatusName\":\"%s\",\"readStatus\":%ld,\"readStatusName\":\"%s\",\"writeStatus\":%ld,\"writeStatusName\":\"%s\",\"last\":\"%s\",\"lastAgeMs\":%lu},"
                                      "\"can\":{\"started\":%s,\"fd\":%s,\"brs\":%s,\"listenOnly\":%s,\"binaryStream\":%s,\"filterEnabled\":%s,\"filterExt\":%s,\"filterStart\":\"0x%lX\",\"filterEnd\":\"0x%lX\",\"nominal\":%lu,\"data\":%lu,\"rx\":%lu,\"tx\":%lu,\"rxBytes\":%lu,\"txBytes\":%lu,\"rxClassic\":%lu,\"txClassic\":%lu,\"rxFd\":%lu,\"txFd\":%lu,\"features\":%lu,\"cap\":\"%s\",\"rxErrors\":%lu,\"txErrors\":%lu,\"txEnqueued\":%lu,\"txHwDone\":%lu,\"txHwErrors\":%lu,\"busErrors\":%lu,\"rxOverruns\":%lu,\"busState\":%u,\"initStatus\":%ld,\"initStatusName\":\"%s\",\"readStatus\":%ld,\"readStatusName\":\"%s\",\"writeStatus\":%ld,\"writeStatusName\":\"%s\",\"last\":\"%s\",\"lastAgeMs\":%lu,\"lastFrame\":{\"valid\":%s,\"dir\":\"%s\",\"id\":%lu,\"idHex\":\"0x%03lX\",\"dlc\":%u,\"len\":%u,\"fd\":%s,\"brs\":%s,\"ext\":%s,\"rtr\":%s,\"data\":\"%s\"}},"
                                      "\"ui\":{\"fps\":%lu,\"lastUs\":%lu,\"avgUs\":%lu,\"maxUs\":%lu,\"slowFrames\":%lu,\"tickMs\":%lu,\"tickClamp\":%lu,\"lateFrames\":%lu,\"lateMaxMs\":%lu,\"rebuilds\":%lu,\"selection\":%lu,\"heapFree\":%lu,\"heapMin\":%lu,\"lvglFreePct\":%lu,\"stackMin\":%lu,\"page\":%u,\"menuIndex\":%u,\"totalFrames\":%llu,\"queuePeak\":%lu,\"queueDrops\":%lu,\"queueCoalesced\":%lu,\"editMode\":%u,\"windowStart\":%u,\"focusRect\":[%d,%d,%d,%d],\"brightnessChanges\":%lu,\"lastFlushRect\":[%d,%d,%d,%d]},"
                                      "\"media\":{\"source\":%u,\"sourceName\":\"%s\",\"boot\":%s,\"bootSource\":%u,\"bootSourceName\":\"%s\",\"gifFile\":\"%s\",\"bmpFile\":\"%s\",\"viewGifFile\":\"%s\",\"viewBmpFile\":\"%s\",\"bootGifFile\":\"%s\",\"bootBmpFile\":\"%s\"},"
                                      "\"style\":{\"animation\":%u,\"brightness\":%u,\"idleSec\":%u,\"lightTheme\":%s,\"theme\":%u,\"themeName\":\"%s\"},"
                                      "\"ota\":{\"started\":%s,\"running\":%s,\"ready\":%s,\"failed\":%s,\"error\":%ld,\"errorName\":\"%s\",\"received\":%lu,\"total\":%lu,\"run\":\"%s\",\"next\":\"%s\",\"message\":\"%s\"},"
                                      "\"storage\":{\"ready\":%s,\"total\":%lu,\"used\":%lu,\"gif\":%s,\"gifBytes\":%lu,\"bmp\":%s,\"bmpBytes\":%lu,\"files\":%s},"
                                      "\"device\":{\"project\":\"%s\",\"fw\":\"%s\",\"idf\":\"%s\",\"build\":\"%s\",\"flash\":\"16MB\",\"psram\":\"8MB\",\"uptime\":%lu,\"reset\":%d,\"resetName\":\"%s\",\"author\":\"%s\",\"github\":\"%s\"}}",
                                      static_cast<unsigned>(wifiModeValue(state.settings.wifiMode)),
                                      bandValue(state.settings.wifiBand),
                                      ssidJson,
                                      apSsidJson,
                                      state.settings.wifiPassword[0] != '\0' ? "true" : "false",
                                      static_cast<unsigned long>(state.settings.uartBaud),
                                      dataModeName(state.settings.dataMode),
                                      static_cast<unsigned>(state.settings.uartChannel),
                                      uartChannelName(state.settings.uartChannel),
                                      state.ip,
                                      state.apStarted ? "true" : "false",
                                      state.staConnected ? "true" : "false",
                                      state.apClients,
                                      udpIp,
                                      apIp,
                                      state.settings.phoneMirrorEnabled ? "true" : "false",
                                      phoneIp,
                                      (g_networkSwitching || state.wifiPresetSwitching) ? "true" : "false",
                                      wifiLastSwitchJson,
                                      state.settings.udpLocalPort,
                                      state.settings.udpRemotePort, static_cast<unsigned>(state.settings.udpCanPort), static_cast<unsigned>(state.settings.udpRawMirrorPort), state.settings.rawMirrorEnabled ? "true" : "false", state.settings.strictPureData ? "true" : "false",
                                      static_cast<unsigned long>(rawForwardErrors()),
                                      static_cast<unsigned long>(rawQueueDrops()),
                                      static_cast<unsigned long>(rawSendRetries()),
                                      static_cast<unsigned long>(state.uartRxBytes),
                                      static_cast<unsigned long>(state.uartTxBytes),
                                      lastUartJson,
                                      static_cast<unsigned long>(state.uartPhysicalRxBytes),
                                      static_cast<unsigned long>(state.uart1PhysicalRxBytes),
                                      static_cast<unsigned long>(state.uart2PhysicalRxBytes), static_cast<unsigned>(state.settings.fixedFrameLen), static_cast<unsigned>(state.settings.fixedSampleType), static_cast<unsigned>(state.settings.fixedChannels), state.settings.fixedBigEndian ? "true" : "false", static_cast<unsigned>(state.settings.fixedSyncLen), fixedSyncHex, static_cast<unsigned>(state.settings.fixedTailLen), fixedTailHex,
                                      state.settings.uartFrame.enabled ? "true" : "false",
                                      static_cast<unsigned>(state.settings.uartFrame.headLen),
                                      uartFrameHeadHex,
                                      static_cast<unsigned>(state.settings.uartFrame.tailLen),
                                      uartFrameTailHex,
                                      static_cast<unsigned long>(uartFrameCount()),
                                      static_cast<unsigned long>(uartFrameOverflows()),
                                      uartFrameLastJson,
                                      static_cast<unsigned long>(state.uartRxBytes),
                                      static_cast<unsigned long>(state.uartTxBytes),
                                      static_cast<unsigned long>(state.uartRxPackets),
                                      static_cast<unsigned long>(state.uartTxPackets),
                                      static_cast<unsigned long>(state.uartStm32Frames),
                                      state.uartStm32LastValid ? "true" : "false",
                                      static_cast<unsigned long>(state.uartStm32PhaseA),
                                      static_cast<unsigned long>(state.uartStm32PhaseB),
                                      static_cast<unsigned long>(state.uartStm32PhaseC),
                                      static_cast<unsigned long>(state.uartA55aFrames),
                                      static_cast<unsigned long>(state.uartRawPackets),
                                      static_cast<unsigned long>(state.uartTextFrames),
                                      static_cast<unsigned long>(state.uartG431StatusFrames),
                                      static_cast<unsigned long>(state.uartG431CanFrames),
                                      lastUartTextTypeJson,
                                      lastUartTextJson,
                                      state.uartG431CanStatusValid ? "true" : "false",
                                      static_cast<unsigned long>(state.uartG431CanRxFrames),
                                      static_cast<unsigned long>(state.uartG431CanTxFrames),
                                      static_cast<unsigned long>(state.uartG431CanErrors),
                                      static_cast<unsigned long>(state.uartG431CanRxBytes),
                                      static_cast<unsigned long>(state.uartG431CanTxBytes),
                                      static_cast<unsigned long>(state.uartG431CanRxFdFrames),
                                      static_cast<unsigned long>(state.uartG431CanTxFdFrames),
                                      g431CanBusJson,
                                      static_cast<unsigned long>(state.uartG431CanLastId),
                                      static_cast<unsigned long>(state.uartG431CanLastId),
                                      static_cast<unsigned>(state.uartG431CanLastDlc),
                                      static_cast<unsigned>(state.uartG431CanLastLen),
                                      g431CanLastFlagsJson,
                                      g431CanLastDataJson,
                                      g431CanFilterJson,
                                      static_cast<unsigned long>(state.uartG431CanFilterStart),
                                      static_cast<unsigned long>(state.uartG431CanFilterEnd),
                                      state.uartG431CanFilterExt ? "true" : "false",
                                      state.uartG431CanHwFilter ? "true" : "false",
                                      static_cast<unsigned long>(state.uartG431CanFilterDrops),
                                      static_cast<unsigned long>(state.uartG431CanFilterLastId),
                                      static_cast<unsigned>(state.uartG431CanFilterLastLen),
                                      static_cast<unsigned long>(state.uartG431CanTxQueue),
                                      static_cast<unsigned long>(state.uartG431CanTxQueueDrops),
                                      static_cast<unsigned long>(state.uartSyncDrops),
                                      static_cast<unsigned long>(state.uartParseErrors),
                                      static_cast<unsigned long>(state.uartReadErrors),
                                      static_cast<unsigned long>(state.uart1ReadErrors),
                                      static_cast<unsigned long>(state.uart2ReadErrors),
                                      static_cast<unsigned long>(state.uartWriteErrors),
                                      static_cast<unsigned long>(state.uartHwFrameErrors),
                                      static_cast<unsigned long>(state.uartHwParityErrors),
                                      static_cast<unsigned long>(state.uartHwFifoOverflows),
                                      static_cast<unsigned long>(state.uartHwBufferFull),
                                      static_cast<long>(state.uartLastInitStatus),
                                      statusName(state.uartLastInitStatus),
                                      static_cast<long>(state.uartLastReadStatus),
                                      statusName(state.uartLastReadStatus),
                                      static_cast<long>(state.uartLastWriteStatus),
                                      statusName(state.uartLastWriteStatus),
                                      lastUartJson,
                                      static_cast<unsigned long>(uartLastAgeMs),
                                      state.canStarted ? "true" : "false",
                                      state.settings.canFdEnabled ? "true" : "false",
                                      state.settings.canBitrateSwitch ? "true" : "false", state.settings.canListenOnly ? "true" : "false", state.settings.canBinaryStream ? "true" : "false",
                                      state.settings.canFilterEnabled ? "true" : "false", state.settings.canFilterExt ? "true" : "false",
                                      static_cast<unsigned long>(state.settings.canFilterStart), static_cast<unsigned long>(state.settings.canFilterEnd),
                                      static_cast<unsigned long>(state.settings.canNominalBitrate),
                                      static_cast<unsigned long>(state.settings.canDataBitrate),
                                      static_cast<unsigned long>(state.canRxFrames),
                                      static_cast<unsigned long>(state.canTxFrames),
                                      static_cast<unsigned long>(state.canRxBytes),
                                      static_cast<unsigned long>(state.canTxBytes),
                                      static_cast<unsigned long>(canRxClassicFrames),
                                      static_cast<unsigned long>(canTxClassicFrames),
                                      static_cast<unsigned long>(state.canRxFdFrames),
                                      static_cast<unsigned long>(state.canTxFdFrames),
                                      static_cast<unsigned long>(state.canFeatures),
                                      canCap,
                                      static_cast<unsigned long>(state.canRxErrors),
                                      static_cast<unsigned long>(state.canTxErrors),
                                      static_cast<unsigned long>(state.canTxEnqueued),
                                      static_cast<unsigned long>(state.canTxHwDone),
                                      static_cast<unsigned long>(state.canTxHwErrors),
                                      static_cast<unsigned long>(state.canBusErrors),
                                      static_cast<unsigned long>(state.canRxOverruns),
                                      static_cast<unsigned>(state.canBusState),
                                      static_cast<long>(state.canLastInitStatus),
                                      statusName(state.canLastInitStatus),
                                      static_cast<long>(state.canLastReadStatus),
                                      statusName(state.canLastReadStatus),
                                      static_cast<long>(state.canLastWriteStatus),
                                      statusName(state.canLastWriteStatus),
                                      lastCanJson,
                                      static_cast<unsigned long>(canLastAgeMs),
                                      state.canLastValid ? "true" : "false",
                                      state.canLastTx ? "tx" : "rx",
                                      static_cast<unsigned long>(state.canLastId),
                                      static_cast<unsigned long>(state.canLastId),
                                      static_cast<unsigned>(state.canLastDlc),
                                      static_cast<unsigned>(state.canLastPayloadBytes),
                                      state.canLastFd ? "true" : "false",
                                      state.canLastBrs ? "true" : "false",
                                      state.canLastExtended ? "true" : "false",
                                      state.canLastRemote ? "true" : "false",
                                      canLastDataJson,
                                      static_cast<unsigned long>(state.uiFramesPerSec),
                                      static_cast<unsigned long>(state.uiHandlerLastUs),
                                      static_cast<unsigned long>(state.uiHandlerAvgUs),
                                      static_cast<unsigned long>(state.uiHandlerMaxUs),
                                      static_cast<unsigned long>(state.uiSlowFramesPerSec),
                                      static_cast<unsigned long>(state.uiTickLastMs),
                                      static_cast<unsigned long>(state.uiTickClampFramesPerSec),
                                      static_cast<unsigned long>(state.uiLateFramesPerSec),
                                      static_cast<unsigned long>(state.uiLateMaxMs),
                                      static_cast<unsigned long>(state.uiRebuildsPerSec),
                                      static_cast<unsigned long>(state.uiSelectionRefreshesPerSec),
                                      static_cast<unsigned long>(state.uiHeapFreeBytes),
                                      static_cast<unsigned long>(state.uiHeapMinFreeBytes),
                                      static_cast<unsigned long>(state.uiLvglFreePct),
                                      static_cast<unsigned long>(state.uiTaskStackMinWords),
                                      static_cast<unsigned>(state.page),
                                      static_cast<unsigned>(diag.menuIndex),
                                      static_cast<unsigned long long>(diag.totalFrames),
                                      static_cast<unsigned long>(diag.queuePeak),
                                      static_cast<unsigned long>(diag.queueDrops),
                                      static_cast<unsigned long>(diag.queueCoalesced),
                                      static_cast<unsigned>(diag.editMode),
                                      static_cast<unsigned>(diag.windowStart),
                                      diag.focusX,
                                      diag.focusY,
                                      diag.focusW,
                                      diag.focusH,
                                      static_cast<unsigned long>(diag.brightnessChanges),
                                      diag.lastFlushX,
                                      diag.lastFlushY,
                                      diag.lastFlushW,
                                      diag.lastFlushH,
                                      static_cast<unsigned>(state.settings.mediaSource),
                                      mediaName(state.settings.mediaSource),
                                      state.settings.bootMediaEnabled ? "true" : "false",
                                      static_cast<unsigned>(state.settings.bootMediaSource),
                                      mediaName(state.settings.bootMediaSource),
                                      mediaGifFileJson,
                                      mediaBmpFileJson,
                                      viewMediaGifFileJson,
                                      viewMediaBmpFileJson,
                                      bootMediaGifFileJson,
                                      bootMediaBmpFileJson,
                                      static_cast<unsigned>(state.settings.animation),
                                      static_cast<unsigned>(state.settings.brightness),
                                      static_cast<unsigned>(state.settings.idleTimeoutSec),
                                      state.settings.lightTheme ? "true" : "false",
                                      static_cast<unsigned>(state.settings.theme),
                                      themeName(state.settings.theme),
                                      state.otaStarted ? "true" : "false",
                                      ota.running ? "true" : "false",
                                      ota.updateReady ? "true" : "false",
                                      ota.failed ? "true" : "false",
                                      static_cast<long>(ota.failed ? ESP_FAIL : ESP_OK),
                                      ota.failed ? "ESP_FAIL" : "ESP_OK",
                                      static_cast<unsigned long>(ota.receivedBytes),
                                      static_cast<unsigned long>(ota.totalBytes),
                                      otaRunJson,
                                      otaNextJson,
                                      otaMessageJson,
                                      storageOk ? "true" : "false",
                                      static_cast<unsigned long>(storageTotal),
                                      static_cast<unsigned long>(storageUsed),
                                      gifExists ? "true" : "false",
                                      static_cast<unsigned long>(gifBytes),
                                      bmpExists ? "true" : "false",
                                      static_cast<unsigned long>(bmpBytes),
                                      mediaFilesJson.get(),
                                      projectJson,
                                      fwJson,
                                      idfJson,
                                      buildJson,
                                      static_cast<unsigned long>(uptimeSec),
                                      static_cast<int>(resetReason),
                                      resetReasonName(resetReason),
                                      "Cloud-Lightning",
                                      "github.com/Cloud-Lightning");
    if (written < 0 || static_cast<std::size_t>(written) >= kConfigJsonCapacity) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "config json overflow");
        return ESP_FAIL;
    }
    return sendChunkedText(req, body.get(), "application/json");
}

esp_err_t postMediaHandler(httpd_req_t *req)
{
    if (req->content_len <= 0 || req->content_len > kMaxMediaUploadBytes) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "media too large");
        return ESP_FAIL;
    }
    ScopedMediaUploadPause pauseUdpRx;

    char nameBuf[64]{};
    const int hdr = httpd_req_get_hdr_value_len(req, "X-File-Name");
    if (hdr > 0 && hdr < static_cast<int>(sizeof(nameBuf))) {
        if (httpd_req_get_hdr_value_str(req, "X-File-Name", nameBuf, sizeof(nameBuf)) != ESP_OK) {
            std::snprintf(nameBuf, sizeof(nameBuf), "media.gif");
        }
        urlDecode(nameBuf);
    } else {
        std::snprintf(nameBuf, sizeof(nameBuf), "media.gif");
    }

    MediaFileKind mediaKind = MediaFileKind::Gif;
    const char *ext = std::strrchr(nameBuf, '.');
    if (ext != nullptr) {
        if (std::strcmp(ext, ".bmp") == 0 || std::strcmp(ext, ".BMP") == 0) {
            mediaKind = MediaFileKind::Bmp;
        } else if (std::strcmp(ext, ".gif") == 0 || std::strcmp(ext, ".GIF") == 0 ||
                   std::strcmp(ext, ".wsa") == 0 || std::strcmp(ext, ".WSA") == 0) {
            mediaKind = MediaFileKind::Gif;
        } else {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unsupported media type");
            return ESP_FAIL;
        }
    } else {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unsupported media type");
        return ESP_FAIL;
    }

    char mediaNameBuf[kMediaFileNameSize]{};
    if (!makeUniqueMediaFileName(nameBuf, mediaKind, mediaNameBuf, sizeof(mediaNameBuf))) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "make media name failed");
        return ESP_FAIL;
    }
    char dest[160]{};
    if (!mediaFilePath(mediaNameBuf, dest, sizeof(dest))) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "make media path failed");
        return ESP_FAIL;
    }
    char tmpDest[180]{};
    std::snprintf(tmpDest, sizeof(tmpDest), "%s.tmp", dest);

    std::remove(tmpDest);
    FILE *fp = std::fopen(tmpDest, "wb");
    if (fp == nullptr) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "open file failed");
        return ESP_FAIL;
    }

    char chunk[2048];
    int remaining = req->content_len;
    while (remaining > 0) {
        const int read = httpd_req_recv(req, chunk, std::min<int>(remaining, sizeof(chunk)));
        if (read <= 0) {
            std::fclose(fp);
            std::remove(tmpDest);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "receive failed");
            return ESP_FAIL;
        }
        if (std::fwrite(chunk, 1, static_cast<std::size_t>(read), fp) != static_cast<std::size_t>(read)) {
            std::fclose(fp);
            std::remove(tmpDest);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write file failed");
            return ESP_FAIL;
        }
        remaining -= read;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (std::fclose(fp) != 0) {
        std::remove(tmpDest);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "close file failed");
        return ESP_FAIL;
    }

    if (std::rename(tmpDest, dest) != 0) {
        std::remove(tmpDest);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "replace file failed");
        return ESP_FAIL;
    }

    withAppState([&](AppState &state) {
        if (mediaKind == MediaFileKind::Gif) {
            std::snprintf(state.settings.mediaGifFile, sizeof(state.settings.mediaGifFile), "%s", mediaNameBuf);
            std::snprintf(state.settings.viewMediaGifFile, sizeof(state.settings.viewMediaGifFile), "%s", mediaNameBuf);
            std::snprintf(state.settings.bootMediaGifFile, sizeof(state.settings.bootMediaGifFile), "%s", mediaNameBuf);
            state.settings.mediaSource = 2U;
            state.settings.bootMediaSource = 2U;
        } else {
            std::snprintf(state.settings.mediaBmpFile, sizeof(state.settings.mediaBmpFile), "%s", mediaNameBuf);
            std::snprintf(state.settings.viewMediaBmpFile, sizeof(state.settings.viewMediaBmpFile), "%s", mediaNameBuf);
            std::snprintf(state.settings.bootMediaBmpFile, sizeof(state.settings.bootMediaBmpFile), "%s", mediaNameBuf);
            state.settings.mediaSource = 3U;
            state.settings.bootMediaSource = 3U;
        }
        requestSaveAppSettings();
    });

    char response[192]{};
    std::snprintf(response,
                  sizeof(response),
                  "{\"ok\":true,\"name\":\"%s\",\"type\":\"%s\",\"bytes\":%d}",
                  mediaNameBuf,
                  mediaKind == MediaFileKind::Gif ? "gif" : "bmp",
                  req->content_len);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, response);
}

bool readFormBody(httpd_req_t *req, char *body, std::size_t bodySize)
{
    if (req == nullptr || body == nullptr || bodySize == 0U || req->content_len <= 0 ||
        req->content_len >= static_cast<int>(bodySize)) {
        return false;
    }
    int remaining = std::min<int>(req->content_len, static_cast<int>(bodySize - 1U));
    int used = 0;
    while (remaining > 0) {
        const int read = httpd_req_recv(req, body + used, remaining);
        if (read <= 0) {
            return false;
        }
        used += read;
        remaining -= read;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    body[used] = '\0';
    return true;
}

esp_err_t postMediaDeleteHandler(httpd_req_t *req)
{
    char body[160]{};
    if (!readFormBody(req, body, sizeof(body))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad delete body");
        return ESP_FAIL;
    }

    char type[8]{};
    if (!getFormValue(body, "type", type, sizeof(type))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing type");
        return ESP_FAIL;
    }

    const bool isGif = std::strcmp(type, "gif") == 0;
    const bool isBmp = std::strcmp(type, "bmp") == 0;
    if (!isGif && !isBmp) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unknown media type");
        return ESP_FAIL;
    }

    char name[kMediaFileNameSize]{};
    const auto current = copyAppState();
    if (!getFormValue(body, "name", name, sizeof(name)) || name[0] == '\0') {
        std::snprintf(name, sizeof(name), "%s", isGif ? current.settings.mediaGifFile : current.settings.mediaBmpFile);
    }
    MediaFileKind kind = MediaFileKind::Bmp;
    if (!mediaFileNameIsSupported(name, &kind) || (isGif != (kind == MediaFileKind::Gif))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad media name");
        return ESP_FAIL;
    }

    const std::uint8_t deletedSource = isGif ? 2U : 3U;
    const bool ok = deleteMediaFile(name);
    if (!ok) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "delete failed");
        return ESP_FAIL;
    }

    withAppState([&](AppState &state) {
        bool changed = false;
        const bool deletedActive = isGif ? (std::strcmp(state.settings.mediaGifFile, name) == 0)
                                         : (std::strcmp(state.settings.mediaBmpFile, name) == 0);
        const bool deletedView = isGif ? (std::strcmp(state.settings.viewMediaGifFile, name) == 0)
                                       : (std::strcmp(state.settings.viewMediaBmpFile, name) == 0);
        const bool deletedBoot = isGif ? (std::strcmp(state.settings.bootMediaGifFile, name) == 0)
                                       : (std::strcmp(state.settings.bootMediaBmpFile, name) == 0);
        if (deletedActive || deletedView || deletedBoot) {
            char next[kMediaFileNameSize]{};
            if (firstMediaFile(kind, next, sizeof(next))) {
                if (isGif && deletedActive) {
                    std::snprintf(state.settings.mediaGifFile, sizeof(state.settings.mediaGifFile), "%s", next);
                } else if (!isGif && deletedActive) {
                    std::snprintf(state.settings.mediaBmpFile, sizeof(state.settings.mediaBmpFile), "%s", next);
                }
                if (isGif && deletedView) {
                    std::snprintf(state.settings.viewMediaGifFile, sizeof(state.settings.viewMediaGifFile), "%s", next);
                } else if (!isGif && deletedView) {
                    std::snprintf(state.settings.viewMediaBmpFile, sizeof(state.settings.viewMediaBmpFile), "%s", next);
                }
                if (isGif && deletedBoot) {
                    std::snprintf(state.settings.bootMediaGifFile, sizeof(state.settings.bootMediaGifFile), "%s", next);
                } else if (!isGif && deletedBoot) {
                    std::snprintf(state.settings.bootMediaBmpFile, sizeof(state.settings.bootMediaBmpFile), "%s", next);
                }
            } else {
                if (isGif) {
                    std::snprintf(state.settings.mediaGifFile, sizeof(state.settings.mediaGifFile), "zio.wsa");
                    std::snprintf(state.settings.viewMediaGifFile, sizeof(state.settings.viewMediaGifFile), "zio.wsa");
                    std::snprintf(state.settings.bootMediaGifFile, sizeof(state.settings.bootMediaGifFile), "zio.wsa");
                } else {
                    std::snprintf(state.settings.mediaBmpFile, sizeof(state.settings.mediaBmpFile), "zio.bmp");
                    std::snprintf(state.settings.viewMediaBmpFile, sizeof(state.settings.viewMediaBmpFile), "zio.bmp");
                    std::snprintf(state.settings.bootMediaBmpFile, sizeof(state.settings.bootMediaBmpFile), "zio.bmp");
                }
                if (state.settings.mediaSource == deletedSource) {
                    state.settings.mediaSource = 2U;
                }
                if (state.settings.bootMediaSource == deletedSource) {
                    state.settings.bootMediaSource = 2U;
                }
            }
            changed = true;
        }
        if (!mediaFileExists(isGif ? state.settings.mediaGifFile : state.settings.mediaBmpFile) &&
            state.settings.mediaSource == deletedSource) {
            state.settings.mediaSource = 2U;
            changed = true;
        }
        if (!mediaFileExists(isGif ? state.settings.mediaGifFile : state.settings.mediaBmpFile) &&
            state.settings.bootMediaSource == deletedSource) {
            state.settings.bootMediaSource = 2U;
            changed = true;
        }
        if (changed) {
            requestSaveAppSettings();
        }
    });

    char nameJson[64]{};
    char response[192]{};
    jsonEscape(name, nameJson, sizeof(nameJson));
    std::snprintf(response, sizeof(response), "{\"ok\":true,\"deleted\":\"%s\",\"name\":\"%s\"}", isGif ? "gif" : "bmp", nameJson);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

esp_err_t postMediaSelectHandler(httpd_req_t *req)
{
    char body[160]{};
    if (!readFormBody(req, body, sizeof(body))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad select body");
        return ESP_FAIL;
    }
    char type[8]{};
    char name[kMediaFileNameSize]{};
    if (!getFormValue(body, "type", type, sizeof(type)) || !getFormValue(body, "name", name, sizeof(name))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing media select fields");
        return ESP_FAIL;
    }
    const bool isGif = std::strcmp(type, "gif") == 0;
    const bool isBmp = std::strcmp(type, "bmp") == 0;
    MediaFileKind kind = MediaFileKind::Bmp;
    if ((!isGif && !isBmp) || !mediaFileNameIsSupported(name, &kind) || (isGif != (kind == MediaFileKind::Gif)) ||
        !mediaFileExists(name)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad media selection");
        return ESP_FAIL;
    }
    withAppState([&](AppState &state) {
        if (isGif) {
            std::snprintf(state.settings.mediaGifFile, sizeof(state.settings.mediaGifFile), "%s", name);
            std::snprintf(state.settings.viewMediaGifFile, sizeof(state.settings.viewMediaGifFile), "%s", name);
            state.settings.mediaSource = 2U;
        } else {
            std::snprintf(state.settings.mediaBmpFile, sizeof(state.settings.mediaBmpFile), "%s", name);
            std::snprintf(state.settings.viewMediaBmpFile, sizeof(state.settings.viewMediaBmpFile), "%s", name);
            state.settings.mediaSource = 3U;
        }
        requestSaveAppSettings();
    });
    char nameJson[64]{};
    char response[192]{};
    jsonEscape(name, nameJson, sizeof(nameJson));
    std::snprintf(response, sizeof(response), "{\"ok\":true,\"selected\":\"%s\",\"name\":\"%s\"}", isGif ? "gif" : "bmp", nameJson);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

esp_err_t postApSsidHandler(httpd_req_t *req)
{
    char body[96]{};
    if (!readFormBody(req, body, sizeof(body))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad ap ssid body");
        return ESP_FAIL;
    }
    char apSsid[33]{};
    if (!getFormValue(body, "apSsid", apSsid, sizeof(apSsid))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing ap ssid");
        return ESP_FAIL;
    }
    if (apSsid[0] == '\0') {
        std::snprintf(apSsid, sizeof(apSsid), "WirelessSerial");
    }
    withAppState([&](AppState &state) {
        std::snprintf(state.settings.apSsid, sizeof(state.settings.apSsid), "%s", apSsid);
        requestSaveAppSettings();
    });
    char apSsidJson[72]{};
    char response[192]{};
    jsonEscape(apSsid, apSsidJson, sizeof(apSsidJson));
    std::snprintf(response,
                  sizeof(response),
                  "{\"ok\":true,\"apSsid\":\"%s\",\"message\":\"saved; apply network or restart AP to use it\"}",
                  apSsidJson);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

esp_err_t postUartSendHandler(httpd_req_t *req)
{
    char body[320]{};
    if (!readFormBody(req, body, sizeof(body))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad uart body");
        return ESP_FAIL;
    }
    char mode[12]{};
    char data[208]{};
    if (!getFormValue(body, "data", data, sizeof(data)) || data[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing uart data");
        return ESP_FAIL;
    }
    const bool hexMode = getFormValue(body, "mode", mode, sizeof(mode)) && std::strcmp(mode, "hex") == 0;
    std::uint8_t bytes[96]{};
    std::size_t byteCount = 0U;
    bool ok = false;
    Status writeStatus = Status::Error;
    const char *responseMode = "text";
    if (hexMode) {
        if (!parseHexBytes(data, bytes, std::size(bytes), byteCount)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad uart hex");
            return ESP_FAIL;
        }
        responseMode = "hex";
        ok = sendUartCommand(bytes, byteCount, &writeStatus);
    } else {
        byteCount = std::strlen(data);
        ok = sendUartCommand(reinterpret_cast<const std::uint8_t *>(data), byteCount, &writeStatus);
    }
    char response[160]{};
    std::snprintf(response,
                  sizeof(response),
                  "{\"uartSent\":%s,\"mode\":\"%s\",\"bytes\":%lu,\"status\":%d,\"statusName\":\"%s\"}",
                  ok ? "true" : "false",
                  responseMode,
                  static_cast<unsigned long>(byteCount),
                  static_cast<int>(writeStatus),
                  statusName(static_cast<std::int32_t>(writeStatus)));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, response);
}

esp_err_t postUdpSendHandler(httpd_req_t *req)
{
    char body[320]{};
    if (!readFormBody(req, body, sizeof(body))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp body");
        return ESP_FAIL;
    }
    char data[208]{};
    if (!getFormValue(body, "data", data, sizeof(data)) || data[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing udp data");
        return ESP_FAIL;
    }
    const AppState state = copyAppState();
    char targetIp[16]{};
    char targetText[24]{};
    std::uint32_t targetPort = state.settings.udpRemotePort;
    bool explicitTarget = false;
    if (getFormValue(body, "target", targetText, sizeof(targetText)) && targetText[0] != '\0') {
        std::uint8_t parsed[4]{};
        if (!parseIp(targetText, parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp target");
            return ESP_FAIL;
        }
        std::snprintf(targetIp,
                      sizeof(targetIp),
                      "%u.%u.%u.%u",
                      static_cast<unsigned>(parsed[0]),
                      static_cast<unsigned>(parsed[1]),
                      static_cast<unsigned>(parsed[2]),
                      static_cast<unsigned>(parsed[3]));
        explicitTarget = true;
    }
    char portText[12]{};
    if (getFormValue(body, "port", portText, sizeof(portText)) && portText[0] != '\0') {
        if (!parseUnsigned(portText, &targetPort) || targetPort == 0U || targetPort > 65535U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp port");
            return ESP_FAIL;
        }
    }
    if (!explicitTarget) {
        if (!state.staConnected || !ipTextToGateway(state.ip, targetIp, sizeof(targetIp))) {
            formatIp(state.settings.udpRemoteIp, targetIp, sizeof(targetIp));
        }
    }
    const std::size_t byteCount = std::strlen(data);
    Status writeStatus = Status::Error;
    bool ok = false;
    if (g_udpLock != nullptr) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
    }
    const bool open = g_udp.isOpen();
    if (open) {
        writeStatus = g_udp.writeTo(ByteView(reinterpret_cast<const std::uint8_t *>(data), byteCount), targetIp, static_cast<std::uint16_t>(targetPort));
        ok = (writeStatus == Status::Ok);
    }
    if (g_udpLock != nullptr) {
        xSemaphoreGive(g_udpLock);
    }

    char response[320]{};
    std::snprintf(response,
                  sizeof(response),
                  "{\"udpSent\":%s,\"udpOpen\":%s,\"bytes\":%lu,\"remote\":\"%s\",\"remotePort\":%lu,\"localPort\":%u,\"staConnected\":%s,\"staIp\":\"%s\",\"targetAuto\":%s,\"status\":%d,\"statusName\":\"%s\"}",
                  ok ? "true" : "false",
                  open ? "true" : "false",
                  static_cast<unsigned long>(byteCount),
                  targetIp,
                  static_cast<unsigned long>(targetPort),
                  static_cast<unsigned>(state.settings.udpLocalPort),
                  state.staConnected ? "true" : "false",
                  state.ip,
                  explicitTarget ? "false" : "true",
                  static_cast<int>(writeStatus),
                  statusName(static_cast<std::int32_t>(writeStatus)));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, response);
}

esp_err_t postCanSendHandler(httpd_req_t *req)
{
    char body[320]{};
    if (!readFormBody(req, body, sizeof(body))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can body");
        return ESP_FAIL;
    }
    char id[12]{};
    char data[208]{};
    if (!getFormValue(body, "id", id, sizeof(id)) || !getFormValue(body, "data", data, sizeof(data)) || id[0] == '\0') {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing can id or data");
        return ESP_FAIL;
    }
    char command[240]{};
    std::snprintf(command, sizeof(command), "CAN:%s#%s", id, data);
    CanFrame can{};
    if (!parseCanCommand(command, &can)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can frame");
        return ESP_FAIL;
    }
    Status writeStatus = Status::Error;
    const bool ok = sendCanCommand(can, &writeStatus);
    char dataJson[3U * 64U + 1U]{};
    int dataUsed = 0;
    const std::uint8_t payloadBytes = std::min<std::uint8_t>(can.dlc, static_cast<std::uint8_t>(can.data.size()));
    for (std::uint8_t i = 0U; i < payloadBytes && dataUsed >= 0 && static_cast<std::size_t>(dataUsed) < sizeof(dataJson); ++i) {
        dataUsed += std::snprintf(dataJson + dataUsed,
                                  sizeof(dataJson) - static_cast<std::size_t>(dataUsed),
                                  "%s%02X",
                                  (i == 0U) ? "" : " ",
                                  static_cast<unsigned>(can.data[i]));
    }
    char response[384]{};
    std::snprintf(response,
                  sizeof(response),
                  "{\"canSent\":%s,\"id\":\"0x%03lX\",\"len\":%u,\"dlc\":%u,\"fd\":%s,\"brs\":%s,\"ext\":%s,\"rtr\":%s,\"data\":\"%s\",\"status\":%d,\"statusName\":\"%s\"}",
                  ok ? "true" : "false",
                  static_cast<unsigned long>(can.id),
                  static_cast<unsigned>(payloadBytes),
                  static_cast<unsigned>(can.dlc),
                  can.fdFrame ? "true" : "false",
                  can.bitrateSwitch ? "true" : "false",
                  can.extendedId ? "true" : "false",
                  can.remoteFrame ? "true" : "false",
                  dataJson,
                  static_cast<int>(writeStatus),
                  statusName(static_cast<std::int32_t>(writeStatus)));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, response);
}

esp_err_t postDiagResetHandler(httpd_req_t *req)
{
    withAppState([](AppState &state) {
        state.uartPhysicalRxBytes = 0U;
        state.uart1PhysicalRxBytes = 0U;
        state.uart2PhysicalRxBytes = 0U;
        state.uartRxBytes = 0U;
        state.uartTxBytes = 0U;
        state.uartRxPackets = 0U;
        state.uartTxPackets = 0U;
        state.uartStm32Frames = 0U;
        state.uartStm32PhaseA = 0U;
        state.uartStm32PhaseB = 0U;
        state.uartStm32PhaseC = 0U;
        state.uartStm32LastValid = false;
        state.uartA55aFrames = 0U;
        state.uartRawPackets = 0U;
        state.uartTextFrames = 0U;
        state.uartG431StatusFrames = 0U;
        state.uartG431CanFrames = 0U;
        state.uartG431CanStatusValid = false;
        state.uartG431CanRxFrames = 0U;
        state.uartG431CanTxFrames = 0U;
        state.uartG431CanErrors = 0U;
        state.uartG431CanRxBytes = 0U;
        state.uartG431CanTxBytes = 0U;
        state.uartG431CanRxFdFrames = 0U;
        state.uartG431CanTxFdFrames = 0U;
        state.uartG431CanLastId = 0U;
        state.uartG431CanFilterStart = 0U;
        state.uartG431CanFilterEnd = 0U;
        state.uartG431CanFilterDrops = 0U;
        state.uartG431CanFilterLastId = 0U;
        state.uartG431CanTxQueue = 0U;
        state.uartG431CanTxQueueDrops = 0U;
        state.uartG431CanLastDlc = 0U;
        state.uartG431CanLastLen = 0U;
        state.uartG431CanFilterLastLen = 0U;
        state.uartG431CanFilterExt = false;
        state.uartG431CanHwFilter = false;
        state.uartSyncDrops = 0U;
        state.uartParseErrors = 0U;
        state.uartReadErrors = 0U;
        state.uart1ReadErrors = 0U;
        state.uart2ReadErrors = 0U;
        state.uartWriteErrors = 0U;
        state.uartHwFrameErrors = 0U;
        state.uartHwParityErrors = 0U;
        state.uartHwFifoOverflows = 0U;
        state.uartHwBufferFull = 0U;
        state.lastUartTick = 0U;
        resetUartFrameStats();
        std::snprintf(state.lastUartFrame, sizeof(state.lastUartFrame), "-");
        std::snprintf(state.lastUart, sizeof(state.lastUart), "-");
        std::snprintf(state.uartPreview, sizeof(state.uartPreview), "-");
        std::snprintf(state.lastUartTextType, sizeof(state.lastUartTextType), "-");
        std::snprintf(state.lastUartText, sizeof(state.lastUartText), "-");
        std::snprintf(state.uartG431CanBus, sizeof(state.uartG431CanBus), "-");
        std::snprintf(state.uartG431CanFilter, sizeof(state.uartG431CanFilter), "-");
        std::snprintf(state.uartG431CanLastFlags, sizeof(state.uartG431CanLastFlags), "---");
        std::snprintf(state.uartG431CanLastData, sizeof(state.uartG431CanLastData), "-");

        state.canRxFrames = 0U;
        state.canTxFrames = 0U;
        state.canRxBytes = 0U;
        state.canTxBytes = 0U;
        state.canRxFdFrames = 0U;
        state.canTxFdFrames = 0U;
        state.canRxErrors = 0U;
        state.canTxErrors = 0U;
        state.lastCanTick = 0U;
        state.canLastValid = false;
        state.canLastTx = false;
        state.canLastId = 0U;
        state.canLastDlc = 0U;
        state.canLastPayloadBytes = 0U;
        state.canLastExtended = false;
        state.canLastRemote = false;
        state.canLastFd = false;
        state.canLastBrs = false;
        state.canLastData.fill(0U);
        std::snprintf(state.lastCan, sizeof(state.lastCan), "-");

        state.uiFramesPerSec = 0U;
        state.uiHandlerLastUs = 0U;
        state.uiHandlerAvgUs = 0U;
        state.uiHandlerMaxUs = 0U;
        state.uiSlowFramesPerSec = 0U;
        state.uiTickLastMs = 0U;
        state.uiTickClampFramesPerSec = 0U;
        state.uiLateFramesPerSec = 0U;
        state.uiLateMaxMs = 0U;
        state.uiRebuildsPerSec = 0U;
        state.uiSelectionRefreshesPerSec = 0U;
    });
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true,\"reset\":\"diagnostics\"}");
}

esp_err_t postConfigHandler(httpd_req_t *req)
{
    if (req->content_len <= 0 || req->content_len >= 1536) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "config body too large");
        return ESP_FAIL;
    }
    char body[1536]{};
    int remaining = std::min<int>(req->content_len, static_cast<int>(sizeof(body) - 1U));
    int used = 0;
    while (remaining > 0) {
        const int read = httpd_req_recv(req, body + used, remaining);
        if (read <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "receive failed");
            return ESP_FAIL;
        }
        used += read;
        remaining -= read;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    body[used] = '\0';

    char baudText[16]{};
    char modeText[16]{};
    char uartChannelText[8]{};
    char wifiModeText[8]{};
    char bandText[8]{};
    char apSsidText[40]{};
    char ssidText[40]{};
    char passText[72]{};
    char udpIpText[24]{};
    char udpLocalText[12]{};
    char udpRemoteText[12]{};
    char apIpText[24]{};
    char canFdText[8]{};
    char canBrsText[8]{};
    char canNomText[16]{};
    char canDataText[16]{};
    char mediaSourceText[8]{};
    char bootMediaText[8]{};
    char bootSourceText[8]{};
    char animText[8]{};
    char brightText[8]{};
    char udpIpTextOut[16]{};
    char apIpTextOut[16]{};
    char ssidJson[72]{};
    char apSsidJson[72]{};
    if (!getFormValue(body, "baud", baudText, sizeof(baudText)) ||
        !getFormValue(body, "mode", modeText, sizeof(modeText))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing baud or mode");
        return ESP_FAIL;
    }

    std::uint32_t baud = 0U;
    if (!parseUnsigned(baudText, &baud)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad baud");
        return ESP_FAIL;
    }
    if (!isSupportedBaud(baud)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unsupported baud");
        return ESP_FAIL;
    }
    DataOutputMode mode = DataOutputMode::AutoDetect;
    if (!parseMode(modeText, &mode)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad mode");
        return ESP_FAIL;
    }
    const auto current = copyAppState();
    UartBridgeChannel uartChannel = current.settings.uartChannel;
    if (getFormValue(body, "uartChannel", uartChannelText, sizeof(uartChannelText))) {
        if (!parseUartChannel(uartChannelText, &uartChannel)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad uart channel");
            return ESP_FAIL;
        }
    }
    WifiMode wifiMode = current.settings.wifiMode;
    if (getFormValue(body, "wifiMode", wifiModeText, sizeof(wifiModeText))) {
        if (!parseWifiMode(wifiModeText, &wifiMode)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad wifi mode");
            return ESP_FAIL;
        }
    }
    WifiBand band = current.settings.wifiBand;
    if (getFormValue(body, "band", bandText, sizeof(bandText))) {
        if (!parseBand(bandText, &band)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad band");
            return ESP_FAIL;
        }
    }
    char wifiSsid[sizeof(current.settings.wifiSsid)]{};
    char wifiPassword[sizeof(current.settings.wifiPassword)]{};
    char apSsid[sizeof(current.settings.apSsid)]{};
    std::snprintf(wifiSsid, sizeof(wifiSsid), "%s", current.settings.wifiSsid);
    std::snprintf(wifiPassword, sizeof(wifiPassword), "%s", current.settings.wifiPassword);
    std::snprintf(apSsid, sizeof(apSsid), "%s", current.settings.apSsid);
    if (getFormValue(body, "apSsid", apSsidText, sizeof(apSsidText))) {
        const char *value = apSsidText[0] != '\0' ? apSsidText : "WirelessSerial";
        std::strncpy(apSsid, value, sizeof(apSsid) - 1U);
        apSsid[sizeof(apSsid) - 1U] = '\0';
    }
    if (getFormValue(body, "ssid", ssidText, sizeof(ssidText)) && ssidText[0] != '\0') {
        std::strncpy(wifiSsid, ssidText, sizeof(wifiSsid) - 1U);
        wifiSsid[sizeof(wifiSsid) - 1U] = '\0';
    }
    if (getFormValue(body, "pass", passText, sizeof(passText)) && passText[0] != '\0') {
        std::strncpy(wifiPassword, passText, sizeof(wifiPassword) - 1U);
        wifiPassword[sizeof(wifiPassword) - 1U] = '\0';
    }
    std::uint8_t udpIp[4]{};
    std::uint8_t apIp[4]{};
    std::uint8_t phoneIp[4]{};
    bool phoneMirror = current.settings.phoneMirrorEnabled;
    std::copy(std::begin(current.settings.udpRemoteIp), std::end(current.settings.udpRemoteIp), std::begin(udpIp));
    std::copy(std::begin(current.settings.apIp), std::end(current.settings.apIp), std::begin(apIp));
    std::copy(std::begin(current.settings.phoneMirrorIp), std::end(current.settings.phoneMirrorIp), std::begin(phoneIp));
    if (getFormValue(body, "udpIp", udpIpText, sizeof(udpIpText)) && !parseIp(udpIpText, udpIp)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp ip");
        return ESP_FAIL;
    }
    if (getFormValue(body, "apIp", apIpText, sizeof(apIpText)) && !parseIp(apIpText, apIp)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad ap ip");
        return ESP_FAIL;
    }
    {
        char phoneMirrorText[8]{};
        char phoneIpText[24]{};
        if (getFormValue(body, "phoneMirrorEnabled", phoneMirrorText, sizeof(phoneMirrorText)) &&
            !parseBool01(phoneMirrorText, &phoneMirror)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad phoneMirrorEnabled");
            return ESP_FAIL;
        }
        if (getFormValue(body, "phoneMirrorIp", phoneIpText, sizeof(phoneIpText))) {
            if (phoneIpText[0] == '\0' || std::strcmp(phoneIpText, "0.0.0.0") == 0) {
                std::memset(phoneIp, 0, sizeof(phoneIp));
            } else if (!parseIp(phoneIpText, phoneIp)) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad phoneMirrorIp");
                return ESP_FAIL;
            }
        }
    }
    std::uint32_t udpLocalPort = current.settings.udpLocalPort;
    std::uint32_t udpRemotePort = current.settings.udpRemotePort;
    if (getFormValue(body, "udpLocal", udpLocalText, sizeof(udpLocalText)) && udpLocalText[0] != '\0') {
        if (!parseUnsigned(udpLocalText, &udpLocalPort) || udpLocalPort == 0U || udpLocalPort > 65535U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp local port");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "udpRemote", udpRemoteText, sizeof(udpRemoteText)) && udpRemoteText[0] != '\0') {
        if (!parseUnsigned(udpRemoteText, &udpRemotePort) || udpRemotePort == 0U || udpRemotePort > 65535U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp remote port");
            return ESP_FAIL;
        }
    }
    bool canFd = current.settings.canFdEnabled;
    std::uint32_t udpCanPort = current.settings.udpCanPort;
    std::uint32_t udpRawMirrorPort = current.settings.udpRawMirrorPort;
    bool rawMirror = current.settings.rawMirrorEnabled;
    bool strictPureData = current.settings.strictPureData;
    bool canListenOnly = current.settings.canListenOnly;
    bool canBinaryStream = current.settings.canBinaryStream;
    bool canFilter = current.settings.canFilterEnabled;
    bool canFilterExt = current.settings.canFilterExt;
    std::uint32_t canFilterStart = current.settings.canFilterStart;
    std::uint32_t canFilterEnd = current.settings.canFilterEnd;
    std::uint32_t fixedFrameLen = current.settings.fixedFrameLen;
    std::uint32_t fixedSampleType = current.settings.fixedSampleType;
    std::uint32_t fixedChannels = current.settings.fixedChannels;
    bool fixedBigEndian = current.settings.fixedBigEndian;
    std::uint32_t fixedSyncLen = current.settings.fixedSyncLen;
    std::uint8_t fixedSyncBytes[4]{};
    std::copy(std::begin(current.settings.fixedSyncBytes), std::end(current.settings.fixedSyncBytes), std::begin(fixedSyncBytes));
    std::uint32_t fixedTailLen = current.settings.fixedTailLen;
    std::uint8_t fixedTailBytes[4]{};
    std::copy(std::begin(current.settings.fixedTailBytes), std::end(current.settings.fixedTailBytes), std::begin(fixedTailBytes));
    char tmpField[16]{};
    if (getFormValue(body, "udpCanPort", tmpField, sizeof(tmpField)) && tmpField[0] != '\0') {
        if (!parseUnsigned(tmpField, &udpCanPort) || udpCanPort == 0U || udpCanPort > 65535U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp can port");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "udpRawMirrorPort", tmpField, sizeof(tmpField)) && tmpField[0] != '\0') {
        if (!parseUnsigned(tmpField, &udpRawMirrorPort) || udpRawMirrorPort == 0U || udpRawMirrorPort > 65535U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad udp raw mirror port");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "rawMirror", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &rawMirror)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad rawMirror");
        return ESP_FAIL;
    }
    if (getFormValue(body, "strictPureData", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &strictPureData)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad strictPureData");
        return ESP_FAIL;
    }
    if (getFormValue(body, "canListenOnly", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &canListenOnly)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canListenOnly");
        return ESP_FAIL;
    }
    if (getFormValue(body, "canBinaryStream", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &canBinaryStream)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canBinaryStream");
        return ESP_FAIL;
    }
    if (getFormValue(body, "canFilter", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &canFilter)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canFilter");
        return ESP_FAIL;
    }
    if (getFormValue(body, "canFilterExt", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &canFilterExt)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canFilterExt");
        return ESP_FAIL;
    }
    if (getFormValue(body, "canFilterStart", tmpField, sizeof(tmpField)) && tmpField[0] != '\0') {
        if (!parseHexCanId(tmpField, &canFilterStart)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canFilterStart");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "canFilterEnd", tmpField, sizeof(tmpField)) && tmpField[0] != '\0') {
        if (!parseHexCanId(tmpField, &canFilterEnd)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canFilterEnd");
            return ESP_FAIL;
        }
    }
    const std::uint32_t maxCanFilterId = canFilterExt ? 0x1FFFFFFFU : 0x7FFU;
    if (canFilterStart > maxCanFilterId || canFilterEnd > maxCanFilterId || canFilterStart > canFilterEnd) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad canFilter range");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedFrameLen", tmpField, sizeof(tmpField)) &&
        (!parseUnsigned(tmpField, &fixedFrameLen) || fixedFrameLen == 0U || fixedFrameLen > 64U)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedFrameLen");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedSampleType", tmpField, sizeof(tmpField)) &&
        (!parseUnsigned(tmpField, &fixedSampleType) || fixedSampleType > 6U)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedSampleType");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedChannels", tmpField, sizeof(tmpField)) &&
        (!parseUnsigned(tmpField, &fixedChannels) || fixedChannels == 0U || fixedChannels > 32U)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedChannels");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedBigEndian", tmpField, sizeof(tmpField)) && !parseBool01(tmpField, &fixedBigEndian)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedBigEndian");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedSyncLen", tmpField, sizeof(tmpField)) &&
        (!parseUnsigned(tmpField, &fixedSyncLen) || fixedSyncLen > 4U)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedSyncLen");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedSyncHex", tmpField, sizeof(tmpField))) {
        std::uint8_t parsedLen = 0U;
        if (!parseOptionalHexBytes(tmpField, fixedSyncBytes, sizeof(fixedSyncBytes), &parsedLen)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedSyncHex");
            return ESP_FAIL;
        }
        fixedSyncLen = parsedLen;
    }
    if (getFormValue(body, "fixedTailLen", tmpField, sizeof(tmpField)) &&
        (!parseUnsigned(tmpField, &fixedTailLen) || fixedTailLen > 4U)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedTailLen");
        return ESP_FAIL;
    }
    if (getFormValue(body, "fixedTailHex", tmpField, sizeof(tmpField))) {
        std::uint8_t parsedLen = 0U;
        if (!parseOptionalHexBytes(tmpField, fixedTailBytes, sizeof(fixedTailBytes), &parsedLen)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad fixedTailHex");
            return ESP_FAIL;
        }
        fixedTailLen = parsedLen;
    }
    UartFrameConfig uartFrame = current.settings.uartFrame;
    {
        char frameHex[96]{};
        if (getFormValue(body, "uartFrameEnabled", tmpField, sizeof(tmpField)) &&
            !parseBool01(tmpField, &uartFrame.enabled)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad uartFrameEnabled");
            return ESP_FAIL;
        }
        if (getFormValue(body, "uartFrameHeadHex", frameHex, sizeof(frameHex))) {
            std::uint8_t parsedLen = 0U;
            if (!parseOptionalHexBytes(frameHex, uartFrame.headBytes, sizeof(uartFrame.headBytes), &parsedLen) ||
                parsedLen == 0U) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad uartFrameHeadHex");
                return ESP_FAIL;
            }
            uartFrame.headLen = parsedLen;
        }
        if (getFormValue(body, "uartFrameTailHex", frameHex, sizeof(frameHex))) {
            std::uint8_t parsedLen = 0U;
            if (!parseOptionalHexBytes(frameHex, uartFrame.tailBytes, sizeof(uartFrame.tailBytes), &parsedLen) ||
                parsedLen == 0U) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad uartFrameTailHex");
                return ESP_FAIL;
            }
            uartFrame.tailLen = parsedLen;
        }
        if (uartFrame.enabled && !uartFrame.valid()) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid uartFrame");
            return ESP_FAIL;
        }
    }
    if (udpCanPort == udpRemotePort || udpCanPort == udpLocalPort ||
        (rawMirror && (udpRawMirrorPort == udpRemotePort || udpRawMirrorPort == udpCanPort || udpRawMirrorPort == udpLocalPort))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "udp port conflict");
        return ESP_FAIL;
    }
    bool canBrs = current.settings.canBitrateSwitch;
    std::uint32_t canNom = current.settings.canNominalBitrate;
    std::uint32_t canData = current.settings.canDataBitrate;
    if (getFormValue(body, "canFd", canFdText, sizeof(canFdText))) {
        if (!parseBool01(canFdText, &canFd)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can fd");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "canBrs", canBrsText, sizeof(canBrsText))) {
        if (!parseBool01(canBrsText, &canBrs)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can brs");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "canNom", canNomText, sizeof(canNomText))) {
        if (!parseUnsigned(canNomText, &canNom)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can nominal");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "canData", canDataText, sizeof(canDataText))) {
        if (!parseUnsigned(canDataText, &canData)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can data");
            return ESP_FAIL;
        }
    }
    const std::uint32_t canFeatures = g_can.features();
    canFd = canFd && ((canFeatures & BSP_CAN_FEATURE_CAN_FD) != 0U);
    canBrs = canFd && canBrs && ((canFeatures & BSP_CAN_FEATURE_BITRATE_SWITCH) != 0U);
    if (!isSupportedCanNominal(canNom)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can nominal");
        return ESP_FAIL;
    }
    if (!isSupportedCanData(canData)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad can data");
        return ESP_FAIL;
    }
    std::uint8_t mediaSource = current.settings.mediaSource;
    std::uint8_t bootSource = current.settings.bootMediaSource;
    bool bootMedia = current.settings.bootMediaEnabled;
    std::uint8_t animation = current.settings.animation;
    std::uint8_t brightness = current.settings.brightness;
    if (getFormValue(body, "mediaSource", mediaSourceText, sizeof(mediaSourceText))) {
        std::uint32_t parsed = 0U;
        if (!parseUnsigned(mediaSourceText, &parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad media source");
            return ESP_FAIL;
        }
        if (parsed > 3U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad media source");
            return ESP_FAIL;
        }
        mediaSource = static_cast<std::uint8_t>(parsed);
    }
    if (getFormValue(body, "bootMedia", bootMediaText, sizeof(bootMediaText))) {
        if (!parseBool01(bootMediaText, &bootMedia)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad boot media");
            return ESP_FAIL;
        }
    }
    if (getFormValue(body, "bootSource", bootSourceText, sizeof(bootSourceText))) {
        std::uint32_t parsed = 0U;
        if (!parseUnsigned(bootSourceText, &parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad boot source");
            return ESP_FAIL;
        }
        if (parsed > 3U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad boot source");
            return ESP_FAIL;
        }
        bootSource = static_cast<std::uint8_t>(parsed);
    }
    if (getFormValue(body, "anim", animText, sizeof(animText))) {
        std::uint32_t parsed = 0U;
        if (!parseUnsigned(animText, &parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad animation");
            return ESP_FAIL;
        }
        if (!isSupportedAnimationPercent(parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad animation");
            return ESP_FAIL;
        }
        animation = static_cast<std::uint8_t>(parsed);
    }
    if (getFormValue(body, "bright", brightText, sizeof(brightText))) {
        std::uint32_t parsed = 0U;
        if (!parseUnsigned(brightText, &parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad brightness");
            return ESP_FAIL;
        }
        if (!isSupportedBrightnessPercent(parsed)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad brightness");
            return ESP_FAIL;
        }
        brightness = static_cast<std::uint8_t>(parsed);
    }
    UiTheme theme = current.settings.theme;
    bool lightTheme = !isDarkTheme(theme);
    char lightThemeText[16]{};
    if (getFormValue(body, "theme", lightThemeText, sizeof(lightThemeText))) {
        if (parseUiTheme(lightThemeText, theme)) {
            lightTheme = !isDarkTheme(theme);
        } else if (strcasecmp(lightThemeText, "light") == 0) {
            theme = UiTheme::Sky;
            lightTheme = true;
        } else if (strcasecmp(lightThemeText, "dark") == 0) {
            theme = UiTheme::Ocean;
            lightTheme = false;
        }
    } else if (getFormValue(body, "lightTheme", lightThemeText, sizeof(lightThemeText))) {
        lightTheme = (std::strcmp(lightThemeText, "1") == 0) || (strcasecmp(lightThemeText, "true") == 0);
        theme = lightTheme ? UiTheme::Sky : UiTheme::Ocean;
    }
    const bool wifiRestartRequired =
        (wifiMode != current.settings.wifiMode) || (band != current.settings.wifiBand) ||
        (std::strcmp(apSsid, current.settings.apSsid) != 0) ||
        (std::strcmp(wifiSsid, current.settings.wifiSsid) != 0) ||
        (std::strcmp(wifiPassword, current.settings.wifiPassword) != 0) ||
        !std::equal(std::begin(apIp), std::end(apIp), std::begin(current.settings.apIp));
    if (wifiRestartRequired && (g_networkSwitching || current.wifiPresetSwitching)) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"wifi switching\"}");
    }
    const bool udpChanged = udpLocalPort != current.settings.udpLocalPort ||
                            udpRemotePort != current.settings.udpRemotePort ||
                            !std::equal(std::begin(udpIp), std::end(udpIp), std::begin(current.settings.udpRemoteIp));
    const bool uartChanged = baud != current.settings.uartBaud ||
                             uartChannel != current.settings.uartChannel ||
                             mode != current.settings.dataMode;
    const bool canChanged = canFd != current.settings.canFdEnabled || canListenOnly != current.settings.canListenOnly ||
                            canBrs != current.settings.canBitrateSwitch ||
                            canNom != current.settings.canNominalBitrate ||
                            canData != current.settings.canDataBitrate ||
                            canFilter != current.settings.canFilterEnabled ||
                            canFilterExt != current.settings.canFilterExt ||
                            canFilterStart != current.settings.canFilterStart ||
                            canFilterEnd != current.settings.canFilterEnd;

    withAppState([&](AppState &state) {
        state.settings.wifiMode = wifiMode;
        state.settings.wifiBand = band;
        std::snprintf(state.settings.apSsid, sizeof(state.settings.apSsid), "%s", apSsid);
        std::snprintf(state.settings.wifiSsid, sizeof(state.settings.wifiSsid), "%s", wifiSsid);
        std::snprintf(state.settings.wifiPassword, sizeof(state.settings.wifiPassword), "%s", wifiPassword);
        state.settings.uartBaud = baud;
        state.settings.uartChannel = uartChannel;
        state.settings.dataMode = mode;
        state.settings.canFdEnabled = canFd;
        state.settings.canBitrateSwitch = canBrs;
        state.settings.canNominalBitrate = canNom;
        state.settings.canDataBitrate = canData;
        state.settings.mediaSource = mediaSource;
        state.settings.bootMediaSource = bootSource;
        if (mediaSource == 2U && !mediaFileExists(state.settings.viewMediaGifFile)) {
            std::snprintf(state.settings.viewMediaGifFile, sizeof(state.settings.viewMediaGifFile), "%s", state.settings.mediaGifFile);
        } else if (mediaSource == 3U && !mediaFileExists(state.settings.viewMediaBmpFile)) {
            std::snprintf(state.settings.viewMediaBmpFile, sizeof(state.settings.viewMediaBmpFile), "%s", state.settings.mediaBmpFile);
        }
        if (bootSource == 2U && !mediaFileExists(state.settings.bootMediaGifFile)) {
            std::snprintf(state.settings.bootMediaGifFile, sizeof(state.settings.bootMediaGifFile), "%s", state.settings.viewMediaGifFile);
        } else if (bootSource == 3U && !mediaFileExists(state.settings.bootMediaBmpFile)) {
            std::snprintf(state.settings.bootMediaBmpFile, sizeof(state.settings.bootMediaBmpFile), "%s", state.settings.viewMediaBmpFile);
        }
        state.settings.bootMediaEnabled = bootMedia;
        state.settings.animation = animation;
        state.settings.brightness = brightness;
        state.settings.theme = theme;
        state.settings.lightTheme = lightTheme;
        state.settings.udpLocalPort = static_cast<std::uint16_t>(udpLocalPort);
        state.settings.udpRemotePort = static_cast<std::uint16_t>(udpRemotePort);
        state.settings.udpCanPort = static_cast<std::uint16_t>(udpCanPort);
        state.settings.udpRawMirrorPort = static_cast<std::uint16_t>(udpRawMirrorPort);
        state.settings.rawMirrorEnabled = rawMirror;
        state.settings.strictPureData = strictPureData;
        state.settings.canListenOnly = canListenOnly;
        state.settings.canBinaryStream = canBinaryStream;
        state.settings.canFilterEnabled = canFilter;
        state.settings.canFilterExt = canFilterExt;
        state.settings.canFilterStart = canFilterStart;
        state.settings.canFilterEnd = canFilterEnd;
        state.settings.fixedFrameLen = static_cast<std::uint8_t>(fixedFrameLen);
        state.settings.fixedSampleType = static_cast<std::uint8_t>(fixedSampleType);
        state.settings.fixedChannels = static_cast<std::uint8_t>(fixedChannels);
        state.settings.fixedBigEndian = fixedBigEndian;
        state.settings.fixedSyncLen = static_cast<std::uint8_t>(fixedSyncLen);
        std::copy(std::begin(fixedSyncBytes), std::end(fixedSyncBytes), std::begin(state.settings.fixedSyncBytes));
        state.settings.fixedTailLen = static_cast<std::uint8_t>(fixedTailLen);
        std::copy(std::begin(fixedTailBytes), std::end(fixedTailBytes), std::begin(state.settings.fixedTailBytes));
        state.settings.uartFrame = uartFrame;
        state.settings.phoneMirrorEnabled = phoneMirror;
        std::copy(std::begin(phoneIp), std::end(phoneIp), std::begin(state.settings.phoneMirrorIp));
        std::copy(std::begin(udpIp), std::end(udpIp), std::begin(state.settings.udpRemoteIp));
        std::copy(std::begin(apIp), std::end(apIp), std::begin(state.settings.apIp));
        requestSaveAppSettings();
    });
    flushPendingSettingsSave(true);
    const bool applied = !uartChanged ? true : reinitUartBridge(baud);
    if (udpChanged && !wifiRestartRequired && g_udpLock) {
        xSemaphoreTake(g_udpLock, portMAX_DELAY);
        if (g_udp.isOpen() || current.wifiStarted) {
            static_cast<void>(initUdpBridge());
        }
        xSemaphoreGive(g_udpLock);
    }
    const bool canApplied = (current.canStarted && !canChanged) || reinitCanBridge();
    const bool networkReconnectStarted = wifiRestartRequired && requestWifiModeApply(wifiMode, band);
    jsonEscape(wifiSsid, ssidJson, sizeof(ssidJson));
    jsonEscape(apSsid, apSsidJson, sizeof(apSsidJson));
    formatIp(udpIp, udpIpTextOut, sizeof(udpIpTextOut));
    formatIp(apIp, apIpTextOut, sizeof(apIpTextOut));

    std::unique_ptr<char[]> response(new (std::nothrow) char[2048]());
    if (!response) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no response buffer");
        return ESP_FAIL;
    }
    char bandOut[8]{};
    std::snprintf(bandOut, sizeof(bandOut), "%s", bandValue(band));
    std::snprintf(response.get(),
                  2048,
                  "{\"ok\":%s,\"wifiRestartRequired\":%s,\"networkReconnect\":%s,\"note\":\"UART/CAN/UDP applied; WiFi/AP mode applied immediately\",\"applied\":{\"wifiMode\":%u,\"band\":\"%s\",\"wifi\":{\"ssid\":\"%s\",\"apSsid\":\"%s\",\"passwordSet\":%s},\"baud\":%lu,\"mode\":\"%s\",\"uartChannel\":%u,\"uartChannelName\":\"%s\",\"udpRemoteIp\":\"%s\",\"apIp\":\"%s\",\"udpLocal\":%lu,\"udpRemote\":%lu,\"can\":{\"fd\":%s,\"brs\":%s,\"nominal\":%lu,\"data\":%lu},\"media\":{\"source\":%u,\"sourceName\":\"%s\",\"boot\":%s,\"bootSource\":%u,\"bootSourceName\":\"%s\"},\"style\":{\"animation\":%u,\"brightness\":%u,\"lightTheme\":%s,\"theme\":%u,\"themeName\":\"%s\"},\"runtime\":{\"uart\":%s,\"can\":%s}}}",
                  (applied && canApplied) ? "true" : "false",
                  wifiRestartRequired ? "true" : "false",
                  networkReconnectStarted ? "true" : "false",
                  static_cast<unsigned>(wifiModeValue(wifiMode)),
                  bandOut,
                  ssidJson,
                  apSsidJson,
                  wifiPassword[0] != '\0' ? "true" : "false",
                  static_cast<unsigned long>(baud),
                  dataModeName(mode),
                  static_cast<unsigned>(uartChannel),
                  uartChannelName(uartChannel),
                  udpIpTextOut,
                  apIpTextOut,
                  static_cast<unsigned long>(udpLocalPort),
                  static_cast<unsigned long>(udpRemotePort),
                  canFd ? "true" : "false",
                  canBrs ? "true" : "false",
                  static_cast<unsigned long>(canNom),
                  static_cast<unsigned long>(canData),
                  static_cast<unsigned>(mediaSource),
                  mediaName(mediaSource),
                  bootMedia ? "true" : "false",
                  static_cast<unsigned>(bootSource),
                  mediaName(bootSource),
                  static_cast<unsigned>(animation),
                  static_cast<unsigned>(brightness),
                  lightTheme ? "true" : "false",
                  static_cast<unsigned>(theme),
                  themeName(theme),
                  applied ? "true" : "false",
                  canApplied ? "true" : "false");
    return sendChunkedText(req, response.get(), "application/json");
}

esp_err_t getWifiPresetsHandler(httpd_req_t *req)
{
    const AppState state = copyAppState();
    char activeSsidJson[96]{};
    char lastSwitchJson[128]{};
    jsonEscape(state.settings.wifiSsid, activeSsidJson, sizeof(activeSsidJson));
    jsonEscape(state.wifiLastSwitch, lastSwitchJson, sizeof(lastSwitchJson));
    std::unique_ptr<char[]> out(new (std::nothrow) char[1536]());
    if (!out) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no buffer");
        return ESP_FAIL;
    }
    int used = std::snprintf(out.get(), 1536,
                             "{\"switching\":%s,\"lastSwitch\":\"%s\",\"activeSsid\":\"%s\",\"ip\":\"%s\",\"presets\":[",
                             (g_networkSwitching || state.wifiPresetSwitching) ? "true" : "false",
                             lastSwitchJson, activeSsidJson, state.ip);
    for (std::size_t i = 0U; i < kMaxWifiPresets && used > 0 && used < 1400; ++i) {
        char ssidJson[96]{};
        jsonEscape(state.settings.wifiPresets[i].ssid, ssidJson, sizeof(ssidJson));
        used += std::snprintf(out.get() + used, 1536 - static_cast<std::size_t>(used),
                              "%s{\"slot\":%u,\"used\":%s,\"ssid\":\"%s\"}",
                              (i == 0U) ? "" : ",",
                              static_cast<unsigned>(i),
                              state.settings.wifiPresets[i].used ? "true" : "false",
                              ssidJson);
    }
    if (used > 0 && used < 1534) {
        std::snprintf(out.get() + used, 1536 - static_cast<std::size_t>(used), "]}");
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, out.get());
}

esp_err_t postWifiPresetsHandler(httpd_req_t *req)
{
    if (req->content_len <= 0 || req->content_len >= 768) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad body");
        return ESP_FAIL;
    }
    char body[768]{};
    int rem = req->content_len;
    int got = 0;
    while (rem > 0) {
        const int r = httpd_req_recv(req, body + got, rem);
        if (r <= 0) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv fail");
            return ESP_FAIL;
        }
        got += r;
        rem -= r;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    body[got] = '\0';

    const AppState cur = copyAppState();
    if (g_networkSwitching || cur.wifiPresetSwitching) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"wifi switching\"}");
    }

    char action[16]{};
    char slotText[8]{};
    char ssid[128]{};
    char pass[256]{};
    char overwriteText[8]{};
    if (!getFormValue(body, "action", action, sizeof(action)) ||
        !getFormValue(body, "slot", slotText, sizeof(slotText))) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing action or slot");
        return ESP_FAIL;
    }
    std::uint32_t slot = 0U;
    if (!parseUnsigned(slotText, &slot) || slot >= kMaxWifiPresets) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad slot");
        return ESP_FAIL;
    }
    bool overwrite = false;
    if (getFormValue(body, "overwrite", overwriteText, sizeof(overwriteText))) {
        static_cast<void>(parseBool01(overwriteText, &overwrite));
    }

    if (std::strcmp(action, "save") == 0) {
        if (!getFormValue(body, "ssid", ssid, sizeof(ssid)) ||
            !getFormValue(body, "pass", pass, sizeof(pass))) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing ssid or pass");
            return ESP_FAIL;
        }
        const std::size_t ssidLen = std::strlen(ssid);
        const std::size_t passLen = std::strlen(pass);
        if (ssidLen < 1U || ssidLen > 31U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "ssid must be 1-31 bytes");
            return ESP_FAIL;
        }
        if (passLen < 8U || passLen > 63U) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "pass must be 8-63 bytes");
            return ESP_FAIL;
        }
        if (cur.settings.wifiPresets[slot].used && !overwrite) {
            httpd_resp_set_status(req, "409 Conflict");
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_sendstr(req, "{\"ok\":false,\"needConfirm\":true,\"reason\":\"slot_occupied\"}");
        }
        for (std::size_t i = 0U; i < kMaxWifiPresets; ++i) {
            if (i != slot && cur.settings.wifiPresets[i].used &&
                std::strcmp(cur.settings.wifiPresets[i].ssid, ssid) == 0 && !overwrite) {
                httpd_resp_set_status(req, "409 Conflict");
                httpd_resp_set_type(req, "application/json");
                return httpd_resp_sendstr(req, "{\"ok\":false,\"needConfirm\":true,\"reason\":\"duplicate_ssid\"}");
            }
        }
        withAppState([&](AppState &state) {
            auto &p = state.settings.wifiPresets[slot];
            p.used = true;
            std::memcpy(p.ssid, ssid, ssidLen + 1U);
            std::memcpy(p.password, pass, passLen + 1U);
            std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "saved:%u", static_cast<unsigned>(slot));
            requestSaveAppSettings();
        });
        std::memset(pass, 0, sizeof(pass));
        flushPendingSettingsSave(true);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":true,\"action\":\"save\"}");
    }
    if (std::strcmp(action, "delete") == 0) {
        withAppState([&](AppState &state) {
            state.settings.wifiPresets[slot] = WifiPreset{};
            std::snprintf(state.wifiLastSwitch, sizeof(state.wifiLastSwitch), "deleted:%u", static_cast<unsigned>(slot));
            requestSaveAppSettings();
        });
        flushPendingSettingsSave(true);
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":true,\"action\":\"delete\"}");
    }
    if (std::strcmp(action, "switch") == 0) {
        if (!cur.settings.wifiPresets[slot].used) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty slot");
            return ESP_FAIL;
        }
        if (!requestWifiPresetSwitch(static_cast<std::uint8_t>(slot))) {
            httpd_resp_set_status(req, "409 Conflict");
            httpd_resp_set_type(req, "application/json");
            return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"switch_rejected\"}");
        }
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":true,\"accepted\":true,\"action\":\"switch\"}");
    }
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad action");
    return ESP_FAIL;
}

} // namespace

esp_err_t getScreenRawHandler(httpd_req_t *req)
{
    constexpr std::size_t kFrameBytes = static_cast<std::size_t>(kDisplayWidth) * kDisplayHeight * 2U;
    std::unique_ptr<std::uint8_t[]> buf(new (std::nothrow) std::uint8_t[kFrameBytes]);
    if (!buf) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no screen buffer");
        return ESP_FAIL;
    }
    if (!copyScreenFramebuffer(buf.get(), kFrameBytes)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "screen not ready");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, reinterpret_cast<const char *>(buf.get()), static_cast<ssize_t>(kFrameBytes));
}

bool initWebConfig()
{
    const auto rootPage = g_ota.registerGet("/", configPageHandler);
    const auto page = g_ota.registerGet("/config", configPageHandler);
    const auto apiGet = g_ota.registerGet("/api/config", getConfigHandler);
    const auto presetsGet = g_ota.registerGet("/api/wifi/presets", getWifiPresetsHandler);
    const auto presetsPost = g_ota.registerPost("/api/wifi/presets", postWifiPresetsHandler);
    const auto screenGet = g_ota.registerGet("/api/screen.raw", getScreenRawHandler);
    const auto apiPost = g_ota.registerPost("/api/config", postConfigHandler);
    const auto apSsidPost = g_ota.registerPost("/api/ap-ssid", postApSsidHandler);
    const auto mediaPost = g_ota.registerPost("/api/media", postMediaHandler);
    const auto mediaDeletePost = g_ota.registerPost("/api/media/delete", postMediaDeleteHandler);
    const auto mediaSelectPost = g_ota.registerPost("/api/media/select", postMediaSelectHandler);
    const auto uartPost = g_ota.registerPost("/api/uart/send", postUartSendHandler);
    const auto udpPost = g_ota.registerPost("/api/udp/send", postUdpSendHandler);
    const auto canPost = g_ota.registerPost("/api/can/send", postCanSendHandler);
    const auto diagResetPost = g_ota.registerPost("/api/diag/reset", postDiagResetHandler);
    return (rootPage == Status::Ok) && (page == Status::Ok) && (apiGet == Status::Ok) &&
           (presetsGet == Status::Ok) && (presetsPost == Status::Ok) && (screenGet == Status::Ok) &&
           (apiPost == Status::Ok) && (apSsidPost == Status::Ok) &&
           (mediaPost == Status::Ok) && (mediaDeletePost == Status::Ok) && (mediaSelectPost == Status::Ok) &&
           (uartPost == Status::Ok) && (udpPost == Status::Ok) && (canPost == Status::Ok) &&
           (diagResetPost == Status::Ok);
}

} // namespace wireless_serial
