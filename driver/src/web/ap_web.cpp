#include "../storage/fault_log.h"
#include "ap_web.h"
#include "../storage/mirror_tuning.h"
#include "../control/lead_stop_learning.h"
#include "../calibration/auto_tune.h"
#include "../storage/mirror_position_storage.h"
#include "../control/mirror_direction.h"
#include <WebServer.h>

// AP의 HTML, CSS, JavaScript 및 설정 요청 처리를 이곳에서 담당한다.
// Wi-Fi, 펌웨어 기록 및 재부팅 실행은 ap_ota.cpp에서 담당한다.

// 1. 공통 테마와 화면 틀
namespace {
String htmlHead(const char *title) {
  String html;
  html.reserve(9000);
  html += "<!DOCTYPE html><html lang='ko'><head>";
  html += "<meta charset='UTF-8'>";
  html +=
      "<meta name='viewport' content='width=device-width, initial-scale=1.0, viewport-fit=cover'>";
  html += "<meta name='apple-mobile-web-app-capable' content='yes'>";
  html += "<meta name='theme-color' content='#0b0f14'>";
  html += "<title>";
  html += title;
  html += "</title><style>";
  html +=
      ":root{color-scheme:dark;--bg:#0c1118;--card:#141c27;--txt:#e8edf3;--muted:#9aa9bb;--line:#293545;--ok:#65dca1;--bad:#f19b9b;}";
  html +=
      "*{box-sizing:border-box;font-family:system-ui,-apple-system,Segoe UI,Roboto,Apple SD Gothic Neo,Malgun Gothic,sans-serif;}";
  html +=
      "body{margin:0;background:var(--bg);color:var(--txt);font-size:14px;line-height:1.6;}button,input{font:inherit;}a{color:var(--ok);}html{scroll-behavior:smooth;}";
  html +=
      ".wrap{max-width:680px;margin:0 auto;padding:28px 20px 40px;}h1{font-size:27px;letter-spacing:-1px;margin:4px 0 6px;font-weight:750;}h2{font-size:20px;letter-spacing:-.5px;margin:0;}h3{font-size:14px;margin:24px 0 12px;}p{margin:8px 0;color:var(--muted);}small,.hint{font-size:12px;color:var(--muted);}.hint{margin:10px 0;line-height:1.7;}";
  html +=
      ".page-header{margin-bottom:22px;}.eyebrow{font-size:11px;font-weight:700;letter-spacing:1.8px;color:var(--ok);}.connection{display:flex;justify-content:space-between;gap:8px;flex-wrap:wrap;margin-bottom:20px;font-size:11px;color:var(--muted);}.connection strong{color:var(--txt);font-variant-numeric:tabular-nums;}.connection-dot{display:inline-block;width:6px;height:6px;border-radius:50%;background:var(--ok);margin-right:7px;vertical-align:1px;}";
  html +=
      ".card{background:var(--card);border:1px solid var(--line);border-radius:18px;padding:22px;margin:14px 0;}.hero{border-top:2px solid var(--ok);}.section-top{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap;margin-bottom:12px;}.pill{display:inline-block;padding:3px 9px;border:1px solid var(--line);border-radius:7px;font-size:11px;color:var(--muted);}.hero .pill{color:var(--ok);border-color:#315345;background:#192f29;}";
  html +=
      ".steps{list-style:none;padding:0;margin:18px 0;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px;counter-reset:step;}.steps li{min-width:0;font-size:12px;color:var(--muted);}.steps li:before{counter-increment:step;content:counter(step);display:block;color:var(--ok);font-size:11px;font-weight:700;margin-bottom:4px;}.steps strong{display:block;color:var(--txt);font-size:13px;margin-bottom:2px;}";
  html +=
      ".choice{display:flex;align-items:flex-start;gap:10px;padding:13px 14px;border:1px solid #39495b;border-radius:11px;margin:16px 0 12px;color:var(--txt);font-size:13px;cursor:pointer;}.choice input{width:18px;height:18px;flex-shrink:0;accent-color:var(--ok);margin:2px 0 0;}.choice small{display:block;margin-top:3px;}";
  html +=
      ".btn{display:block;width:100%;padding:12px 14px;border:1px solid transparent;border-radius:11px;font-size:14px;font-weight:700;cursor:pointer;text-align:center;}.btn:disabled{opacity:.55;cursor:not-allowed;}.btn-primary{background:var(--ok);color:#0b3020;}.btn-secondary{background:#26394a;border-color:#3b5368;color:var(--txt);}.btn-ghost{background:transparent;border-color:var(--line);color:var(--muted);}.btn:focus-visible,summary:focus-visible,a:focus-visible{outline:2px solid var(--ok);outline-offset:4px;}";
  html +=
      ".result{border-top:1px solid var(--line);margin-top:18px;padding-top:14px;}.result .hint{margin-bottom:0;}.result-label{font-size:11px;color:var(--muted);margin:0 0 4px;}.result p{font-size:13px;margin:4px 0;}.notice{background:#19332b;border:1px solid #315345;border-radius:11px;padding:12px 14px;color:#c2efda;margin:14px 0;font-size:13px;}.warning{background:#30291b;border-color:#675534;color:#e6c68b;}";
  html +=
      ".reboot-bar{display:flex;align-items:center;justify-content:space-between;gap:18px;padding:16px 4px 22px;}.reboot-bar p{margin:0;font-size:13px;color:var(--txt);}.reboot-bar small{display:block;}.reboot-bar form{flex:0 0 auto;}.reboot-bar .btn{width:auto;white-space:nowrap;}.group-label{margin:18px 4px 10px;font-size:11px;letter-spacing:.8px;color:var(--muted);}";
  html +=
      ".fold{padding:0;}.fold>summary{list-style:none;cursor:pointer;display:flex;justify-content:space-between;align-items:center;gap:16px;padding:20px 22px;}.fold>summary::-webkit-details-marker{display:none;}.fold>summary:after{content:'+';font-size:22px;font-weight:300;color:var(--muted);flex-shrink:0;}.fold[open]>summary:after{content:'−';}.fold[open]>summary{border-bottom:1px solid var(--line);}.fold-title{display:block;font-size:15px;font-weight:700;color:var(--txt);}.fold-meta{display:block;font-size:12px;color:var(--muted);margin-top:3px;}.fold-body{padding:4px 22px 22px;}.fold .card{padding:0;border:0;margin:20px 0 0;background:transparent;}";
  html +=
      ".tune-grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;}label{display:block;color:var(--muted);font-size:13px;margin:8px 0 6px;}.tune-field{min-width:0;margin:0;}.tune-field>span:first-child{display:block;line-height:1.5;min-height:2.9em;margin-bottom:6px;}.number-wrap{display:flex;align-items:center;gap:6px;background:#0e1620;border:1px solid #354557;border-radius:10px;padding:0 10px;}.number-wrap input{width:100%;min-width:0;color:var(--txt);background:transparent;border:0;padding:11px 0;font-size:16px;outline:none;}.number-wrap:focus-within{border-color:var(--ok);box-shadow:0 0 0 2px #65dca115;}.number-wrap>span{font-size:11px;flex-shrink:0;}.offset-group{min-width:0;border:1px solid var(--line);border-radius:12px;padding:14px;margin:16px 0;}.offset-group legend{font-size:12px;padding:0 6px;}.advanced{border-top:1px solid var(--line);padding:16px 0;margin:18px 0 0;}.advanced summary{cursor:pointer;font-size:13px;color:var(--muted);}.advanced[open] summary{margin-bottom:14px;}.reset-area{padding-bottom:0;}.tune-grid+.btn,form>.btn{margin-top:16px;}";
  html +=
      "input[type=file]{width:100%;padding:12px;border:1px dashed #415468;border-radius:11px;background:#0e1620;color:var(--txt);font-size:13px;}.progress{display:none;margin-top:12px;padding:12px;border-radius:11px;background:#0e1620;color:var(--muted);font-size:13px;}.spin{display:inline-block;width:12px;height:12px;border:2px solid #334155;border-top-color:var(--txt);border-radius:50%;animation:sp .9s linear infinite;margin-right:8px;}@keyframes sp{to{transform:rotate(360deg);}}";
  html +=
      ".status{display:flex;gap:12px;align-items:flex-start;}.icon{flex:0 0 auto;width:34px;height:34px;border-radius:10px;display:flex;align-items:center;justify-content:center;font-weight:900;}.icon.ok{background:#19332b;color:var(--ok);}.icon.bad{background:#392326;color:var(--bad);}.big{font-size:18px;font-weight:700;color:var(--txt);}.mono{font-family:ui-monospace,monospace;font-size:12px;color:var(--muted);}.page-foot{text-align:center;font-size:11px;color:var(--muted);margin-top:28px;}[id]{scroll-margin-top:16px;}";
  html +=
      "@media(max-width:420px){.wrap{padding:20px 14px 32px;}.card{padding:18px;}.fold{padding:0;}.fold>summary{padding:18px;}.fold-body{padding:4px 18px 18px;}.steps{gap:8px;}.steps li{font-size:11px;}.steps strong{font-size:12px;}.reboot-bar{gap:10px;}.reboot-bar .btn{padding:11px;}}";
  html +=
      "@media(max-width:340px){.tune-grid{grid-template-columns:1fr;}.tune-field>span:first-child{min-height:0;}.reboot-bar{align-items:stretch;flex-direction:column;}.reboot-bar .btn{width:100%;}.steps{grid-template-columns:1fr;gap:10px;}.steps li:before{display:inline-block;margin:0 8px 0 0;}.steps strong{display:inline;margin-right:6px;}}";
  html +=
      "@media(prefers-reduced-motion:reduce){html{scroll-behavior:auto;}.spin{animation:none;}}";
  html += "</style></head><body><div class='wrap'>";
  return html;
}

String htmlFoot() {
  return "</div></body></html>";
}

} // namespace

// 2. 이동 및 학습 설정
namespace {
void numberField(String &html, const char *name, const char *label, uint32_t value, uint32_t min,
                 uint32_t max, const char *unit) {
  html += "<label class='tune-field' for='";
  html += name;
  html += "'><span>";
  html += label;
  html +=
      "</span><span class='number-wrap'><input type='number' inputmode='numeric' step='1' required id='";
  html += name;
  html += "' name='";
  html += name;
  html += "' min='";
  html += String(min);
  html += "' max='";
  html += String(max);
  html += "' value='";
  html += String(value);
  html += "'><span>";
  html += unit;
  html += "</span></span></label>";
}

bool readNumber(WebServer &server, const char *key, uint32_t &value) {
  return server.hasArg(key) && mirrorTuningParseUnsigned(server.arg(key).c_str(), value);
}

bool loadForEdit(WebServer &server, MirrorTuning &value) {
  if (mirrorTuningReadStored(value))
    return true;
  // 각 입력 양식은 블롭의 일부만 수정한다. 읽지 못한 다른 필드를 덮어쓰지 않는다.
  server.send(500, "text/plain; charset=utf-8",
              "저장된 설정을 읽지 못했습니다. 움직임·학습 기준 기본값 복원 후 다시 설정해 주세요.");
  return false;
}
}

String mirrorTuningWebForm() {
  MirrorTuning v{};
  const bool readOk = mirrorTuningReadStored(v);
  String h;
  h.reserve(10500);
  h +=
      "<details class='card fold' id='tuning'><summary><span><span class='fold-title'>수동으로 움직임 조정</span><span class='fold-meta'>명령 간격 ";
  h += String(v.slotMs);
  h += "ms · 첫 이동 대기 ";
  h += String(v.initialSettleMs);
  h += "ms · 방향별 미리 멈춤";
  if (!readOk)
    h += " · 저장값 읽기 오류";
  h += "</span></span></summary><div class='fold-body'>";
  h +=
      "<p class='hint'>자동설정 결과를 확인하거나 직접 조정할 때 펼쳐 사용하세요. 저장한 값은 재부팅 후 적용됩니다.</p>";
  if (!readOk)
    h +=
        "<p class='notice'>저장값을 읽지 못해 기본값을 표시합니다. 아래 기본값 복원 후 다시 설정해 주세요.</p>";
  h += "<form method='POST' action='/tuning'><h3>이동과 대기</h3><div class='tune-grid'>";
  numberField(h, "slot", "명령을 보내는 간격", v.slotMs, CONTROL_TASK_PERIOD_MS + 1, 500, "ms");
  numberField(h, "initial", "첫 이동 후 기다리는 시간", v.initialSettleMs, 1, 2000, "ms");
  numberField(h, "correction", "추가 보정 후 기다리는 시간", v.correctionSettleMs, 1, 1000, "ms");
  h +=
      "</div><p class='hint'>좌우 미러에 번갈아 명령을 보냅니다. 같은 미러의 간격은 입력값의 2배입니다.</p>";
  h +=
      "<h3>미리 멈추는 양</h3><p class='hint'>남은 관성을 고려해 목표에 닿기 전에 멈춥니다. 0이면 미리 멈추지 않습니다.</p>";
  for (uint8_t side = 0; side < 2; ++side) {
    h += "<fieldset class='offset-group'><legend>";
    h += side ? "보조석 미러" : "운전석 미러";
    h += "</legend><div class='tune-grid'>";
    for (uint8_t axis = 0; axis < 2; ++axis) {
      for (uint8_t dir = 0; dir < 2; ++dir) {
        char key[8];
        snprintf(key, sizeof(key), "lead%u", side * 4 + axis * 2 + dir);
        const bool positiveCommand =
            (dir == 0) == mirrorPositiveCommandIncreasesVoltage(side == 0, axis != 0);
        const char *label = axis ? (positiveCommand ? "위쪽으로 이동" : "아래쪽으로 이동")
                                 : (positiveCommand ? "오른쪽으로 이동" : "왼쪽으로 이동");
        const auto &a = v.leadStop[side][axis];
        numberField(h, key, label, dir ? a.decreasingMv : a.increasingMv, 0, 1500, "mV");
      }
    }
    h += "</div></fieldset>";
  }
  h += "<h3>최초 추종 생략</h3><div class='tune-grid'>";
  numberField(h, "initial_skip", "목표와 이 차이 이내이면 최초 추종 생략", v.initialSkipMv, 0, 3100,
              "mV");
  h +=
      "</div><p class='hint'>좌우·수평·수직 공통 범위입니다. 각 축 시작 시 원래 목표와 비교하며, 범위 이내이면 최초 추종 없이 안정화 후 추가 보정만 판단합니다. 0이면 정확히 일치할 때만 생략합니다. 자동설정 성공 시 1회 명령의 측정 이동량 × 1.8로 저장됩니다.</p>";
  h += "<h3>멈춘 뒤 추가 보정</h3><div class='tune-grid'>";
  numberField(h, "no_correction", "이 차이까지는 보정하지 않기", v.noCorrectionMv, 0, 3099, "mV");
  numberField(h, "two_frames", "이 차이를 넘으면 2회 보정", v.twoFrameMv, 1, 3100, "mV");
  h +=
      "</div><p class='hint'>두 기준 사이에서는 1회 보정합니다. 보정 횟수는 명령을 보내는 횟수입니다.</p>";
  h +=
      "<button class='btn btn-secondary' type='submit'>움직임 조정값 저장</button><p class='hint'>저장 후 ‘지금 재부팅’을 누르면 적용됩니다.</p></form>";
  h +=
      "<details class='advanced reset-area'><summary>조정값을 처음으로 되돌리기</summary><p>움직임 조정값과 아래 자동 멈춤 학습의 기준을 기본값으로 되돌립니다. 학습 보정 기록·학습 켜짐 설정·저장 위치는 유지합니다.</p>";
  h +=
      "<form method='POST' action='/tuning/defaults' onsubmit=\"return confirm('움직임 조정값과 학습 기준을 기본값으로 되돌릴까요? 학습 보정 기록과 저장 위치는 유지됩니다.');\"><button class='btn btn-ghost' type='submit'>움직임·학습 기준 기본값 복원</button></form></details></div></details>";
  return h;
}

void mirrorTuningWebSave(WebServer &server) {
  MirrorTuning v{};
  if (!loadForEdit(server, v))
    return;
  bool ok = readNumber(server, "initial_skip", v.initialSkipMv) &&
            readNumber(server, "slot", v.slotMs) &&
            readNumber(server, "initial", v.initialSettleMs) &&
            readNumber(server, "correction", v.correctionSettleMs) &&
            readNumber(server, "no_correction", v.noCorrectionMv) &&
            readNumber(server, "two_frames", v.twoFrameMv);
  for (uint8_t side = 0; side < 2; ++side)
    for (uint8_t axis = 0; axis < 2; ++axis)
      for (uint8_t dir = 0; dir < 2; ++dir) {
        char key[8];
        snprintf(key, sizeof(key), "lead%u", side * 4 + axis * 2 + dir);
        uint32_t n = 0;
        const bool valid = readNumber(server, key, n) && n <= 1500;
        ok = ok && valid;
        if (valid) {
          auto &a = v.leadStop[side][axis];
          if (dir)
            a.decreasingMv = static_cast<uint16_t>(n);
          else
            a.increasingMv = static_cast<uint16_t>(n);
        }
      }
  if (!ok) {
    server.send(400, "text/plain; charset=utf-8",
                "모든 항목을 허용 범위의 정수로 입력해 주세요. 저장하지 않았습니다.");
    return;
  }
  if (const char *error = mirrorTuningError(v)) {
    server.send(400, "text/plain; charset=utf-8", error);
    return;
  }
  if (!mirrorTuningSave(v)) {
    server.send(500, "text/plain; charset=utf-8",
                "설정을 저장하지 못했습니다. 기존 설정을 확인하고 다시 시도해 주세요.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?tuning_saved=1", true);
  server.send(303, "text/plain", "");
}

String mirrorLearningCriteriaWebForm(bool saved) {
  MirrorTuning v{};
  const bool readOk = mirrorTuningReadStored(v);
  String h;
  h.reserve(3400);
  h += "<h3>학습을 시작하는 기준</h3>";
  if (saved)
    h += "<p class='notice'>학습 기준을 저장했습니다. 재부팅하면 적용됩니다.</p>";
  if (!readOk)
    h +=
        "<p class='notice'>저장값을 읽지 못해 기본값을 표시합니다. 움직임·학습 기준 기본값 복원 후 다시 설정해 주세요.</p>";
  h +=
      "<p class='hint'>자동설정으로 구한 값 또는 마지막으로 저장한 값입니다. 자동 학습을 켰을 때 사용합니다.</p>";
  h += "<form method='POST' action='/learning/criteria'><div class='tune-grid'>";
  numberField(h, "overshoot", "목표를 지나친 차이 기준", v.overshootMv, 0, 3100, "mV");
  numberField(h, "undershoot", "목표에 못 미친 차이 기준", v.undershootMv, 0, 3100, "mV");
  h +=
      "</div><p class='hint'>최초 이동 후 안정된 위치와 실제 목표의 차이를 봅니다. 입력한 차이를 초과할 때 학습 대상으로 판단합니다. 같은 값이면 대상이 아닙니다.</p>";
  h +=
      "<details class='advanced'><summary>반복 횟수와 학습량 조정</summary><div class='tune-grid'>";
  numberField(h, "streak", "같은 결과가 이어져야 할 횟수", v.learningStreak, 1, 255, "회");
  numberField(h, "step", "한 번 학습할 때 바꾸는 양", v.learningStepMv, 1, 1000, "mV");
  h +=
      "</div><p class='hint'>같은 결과가 설정한 횟수만큼 연속으로 쌓이면 학습 보정값을 바꿉니다.</p></details>";
  h +=
      "<button class='btn btn-secondary' type='submit'>학습 기준 저장</button><p class='hint'>재부팅 후 적용됩니다. 움직임 조정값·학습 보정 기록·학습 켜짐 설정·저장 위치는 유지합니다.</p></form>";
  return h;
}

void mirrorLearningCriteriaWebSave(WebServer &server) {
  MirrorTuning v{};
  if (!loadForEdit(server, v))
    return;
  if (!readNumber(server, "overshoot", v.overshootMv) ||
      !readNumber(server, "undershoot", v.undershootMv) ||
      !readNumber(server, "streak", v.learningStreak) ||
      !readNumber(server, "step", v.learningStepMv)) {
    server.send(400, "text/plain; charset=utf-8",
                "학습 기준의 모든 항목을 허용 범위의 정수로 입력해 주세요. 저장하지 않았습니다.");
    return;
  }
  if (const char *error = mirrorTuningError(v)) {
    server.send(400, "text/plain; charset=utf-8", error);
    return;
  }
  if (!mirrorTuningSave(v)) {
    server.send(500, "text/plain; charset=utf-8",
                "학습 기준을 저장하지 못했습니다. 다시 시도해 주세요.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?criteria_saved=1#learning", true);
  server.send(303, "text/plain", "");
}

// 3. 자동설정
namespace {
const char *errorText(auto_tune::Error e) {
  using auto_tune::Error;
  switch (e) {
    case Error::None:
      return "없음";
    case Error::Interrupted:
      return "전원 중단 또는 재부팅으로 시험이 끝나지 않았습니다.";
    case Error::Park:
      return "P 기어를 확인하지 못했거나 P 상태가 해제됐습니다.";
    case Error::User:
      return "새 레버 또는 방향키 조작으로 취소했습니다.";
    case Error::Communication:
      return "ACTIVE 통신 또는 새 센서값을 확인하지 못했습니다.";
    case Error::Can:
      return "미러 명령 송신에 실패했습니다.";
    case Error::Memory:
      return "측정 자료를 보관할 공간이 부족합니다.";
    case Error::Overflow:
      return "측정 자료가 허용량을 초과했습니다.";
    case Error::Timing:
      return "측정 시각이나 샘플 간격을 확인할 수 없습니다.";
    case Error::Noise:
      return "구동 전 전압이 안정적이지 않습니다.";
    case Error::NoMotion:
      return "이동량이 작거나 리미트에 닿은 것으로 의심됩니다.";
    case Error::WrongDirection:
      return "측정 전압이 예상한 방향으로 변하지 않았습니다.";
    case Error::Unstable:
      return "정지 전압 또는 움직임이 안정적이지 않습니다.";
    case Error::Bounds:
      return "측정 위치나 계산한 설정값이 허용 범위를 벗어났습니다.";
    case Error::Timeout:
      return "대기 또는 시험 제한시간을 초과했습니다.";
    case Error::Temperature:
      return "보드 온도가 높거나 온도를 확인할 수 없어 중단했습니다.";
    case Error::Uncertain:
      return "이동량과 센서 변동을 구분할 수 없습니다.";
    case Error::PreUnstable:
      return "기준 전압 측정 구간에 지속적인 드리프트가 있습니다.";
    case Error::FinalUnstable:
      return "최종 전압 측정 구간에 지속적인 드리프트가 있습니다.";
    case Error::DataInsufficient:
      return "기준 또는 최종 구간의 센서 표본이나 시간 범위가 부족합니다.";
    case Error::RepeatInconsistent:
      return "동일 방향 반복 시험의 이동량이 일치하지 않습니다.";
    case Error::LimitSuspected:
      return "마지막 두 송신 구간과 정지 후 위치가 모두 정체되어 물리 리미트가 의심됩니다. 정지 선행량을 적용하지 않았습니다.";
    case Error::InvalidTuning:
      return "측정값에서 계산한 제어 변수가 유효 범위를 벗어났습니다.";
    default:
      return "저장 처리에 실패했습니다. 저장된 조정값을 확인해 주세요.";
  }
}

String milliMv(int32_t value) {
  char text[32];
  const uint32_t absolute = value < 0 ? static_cast<uint32_t>(-static_cast<int64_t>(value))
                                      : static_cast<uint32_t>(value);
  snprintf(text, sizeof(text), "%s%lu.%03lu", value < 0 ? "-" : "",
           static_cast<unsigned long>(absolute / 1000),
           static_cast<unsigned long>(absolute % 1000));
  return String(text);
}

void appendPulseReading(String &h, const auto_tune::PulseReading &reading) {
  h += "<small>송신 ";
  h += reading.txCount ? "성공"
                       : (reading.error == auto_tune::Error::Can ? "실패" : "성공 기록 없음");
  if (reading.txCount) {
    h += " ";
    h += String(reading.txCount);
    h += "회 · ";
    h += String(static_cast<unsigned long>(reading.txAtUs / 1000));
    h += "ms";
  }
  h += "</small><br>";
  if (!reading.available) {
    h += "미측정";
    return;
  }
  if (reading.error != auto_tune::Error::None) {
    h += "실패 · ";
    h += reading.error == auto_tune::Error::NoMotion ? "실제 이동 없음" : errorText(reading.error);
    return;
  }
  if (reading.diagnosticsValid) {
    if (reading.preSamples && reading.finalSamples) {
      h += milliMv(reading.travelMilliMv);
      h += "mV";
    } else
      h += "이동량 미산출";
    h += "<br><small>평균 ";
    h += reading.preSamples ? milliMv(reading.preMeanMilliMv) : String("미산출");
    h += " → ";
    h += reading.finalSamples ? milliMv(reading.finalMeanMilliMv) : String("미산출");
    h += "mV<br>잡음 폭 ";
    h += String(reading.preNoiseMv);
    h += " / ";
    h += String(reading.finalNoiseMv);
    h += "mV<br>표준편차 ";
    h += milliMv(reading.preStdMilliMv);
    h += " / ";
    h += milliMv(reading.finalStdMilliMv);
    h += "mV<br>드리프트 ";
    h += milliMv(reading.preDriftMilliMv);
    h += " / ";
    h += milliMv(reading.finalDriftMilliMv);
    h += "mV<br>불확실성 경계 ";
    h += milliMv(reading.confidenceMilliMv);
    h += "mV<br>표본 ";
    h += String(reading.preSamples);
    h += " / ";
    h += String(reading.finalSamples);
    h += "<br>기준 구간 종료 ";
    h += String(static_cast<unsigned long>(reading.preEndUs / 1000));
    h += "ms · 각 구간 600ms";
    if (reading.repeatThresholdMilliMv) {
      h += "<br>반복 차이 허용 ";
      h += milliMv(reading.repeatThresholdMilliMv);
      h += "mV";
    }
    h += "</small><br>";
    if (reading.error == auto_tune::Error::None)
      h += "성공";
    else if (reading.error == auto_tune::Error::NoMotion)
      h += "실제 이동 없음";
    else
      h += errorText(reading.error);
    return;
  }
  if (reading.preMv >= 100 && reading.finalMv >= 100) {
    h += String(static_cast<int>(reading.travelMv));
    h += "mV";
    h += "<br><small>기준 ";
    h += String(reading.preMv);
    h += " → 종료 ";
    h += String(reading.finalMv);
    h += "mV · 잡음 ";
    h += String(reading.noiseMv);
    h += "mV · 이전 버전 기록</small>";
  }
  if (reading.error != auto_tune::Error::None) {
    h += "<br><small>";
    h += errorText(reading.error);
    h += "</small>";
  }
}
}

namespace {
void appendStartFailure(String &h) {
  using auto_tune::StartStage;
  auto_tune::StartFailure f{};
  if (!auto_tune::readStartFailure(f))
    return;
  h += "<p><strong>";
  if (f.error == auto_tune::Error::None)
    h += "첫 시험 전압 재확인 후 완료";
  else if (f.requestedFrames)
    h += "첫 구동 요청 후 중단";
  else if (f.stage == StartStage::Sending)
    h += "첫 송신 확인 중 중단";
  else
    h += "첫 구동 요청 전 중단";
  h += "</strong> · ";
  switch (f.stage) {
    case StartStage::Reservation:
      h += "부팅 예약 확인";
      break;
    case StartStage::Tuning:
      h += "저장된 조정값 읽기";
      break;
    case StartStage::Park:
      h += "P 기어와 레버 확인";
      break;
    case StartStage::Active:
      h += "ACTIVE 센서 대기";
      break;
    case StartStage::Baseline:
      h += "송신 전 기준 측정";
      break;
    case StartStage::Sending:
      h += "첫 CAN 송신 확인";
      break;
    default:
      break;
  }
  if (f.error != auto_tune::Error::None) {
    h += " · ";
    h += errorText(f.error);
  }
  if (f.requestedFrames) {
    h += " · 첫 구간 요청 ";
    h += String(f.requestedFrames);
    h += "회 · TWAI 확인 ";
    h += String(f.confirmedFrames);
    h += "회";
  }
  if (f.stage >= StartStage::Park) {
    h += "<br>";
    h += String(f.elapsedMs);
    h += "ms · 기어 ";
    h += String(f.gear);
    h += (f.flags & 1) ? " (최신)" : " (없음/오래됨)";
    h += " · 레버 ";
    h += String(f.lever);
    h += (f.flags & 2) ? " (유효)" : " (무효)";
    h += "<br>ACTIVE ";
    h += (f.flags & 4) ? "예" : "아니오";
    h += " · 보조석 ACK ";
    h += (f.flags & 8) ? "예" : "아니오";
    h += " · 센서 경과 운전석/보조석 ";
    h += String(f.leftAgeMs);
    h += " / ";
    h += String(f.rightAgeMs);
    h += "ms · 수집 ";
    h += String(f.samples);
    h += "개 · 통신 재시도 ";
    h += String(f.retries);
    h += "회";
    const char *axes[] = {"운전석 수평", "운전석 수직", "보조석 수평", "보조석 수직"};
    for (unsigned i = 0; i < 4; ++i) {
      h += i == 0 ? "<br>" : " · ";
      h += axes[i];
      h += " ";
      h += String(f.mv[i]);
      h += "mV";
      if (!(f.validAxes & (1U << i)))
        h += " (무효)";
      if (f.rejectedAxis == i + 1)
        h += " (범위 탈락)";
      if (f.recheckAxis == i + 1) {
        h += " (최초 ";
        h += String(f.firstOutMv);
        h += "mV → ";
        if (f.recheckSamples) {
          h += "재확인 ";
          h += String(f.recheckMv);
          h += "mV";
        } else
          h += "새 유효 표본 없음";
        h += ")";
      }
    }
  }
  h += "</p>";
}
}

namespace {
auto_tune::StoredState &webAutoState() {
  static auto_tune::StoredState state{};
  return state;
}

void pairedLabel(String &h, unsigned segment) {
  h += auto_tune::trialVertical(segment) ? "수직 " : "수평 ";
  h += auto_tune::trialVertical(segment) ? (auto_tune::trialPositive(segment) ? "상향" : "하향")
                                         : (auto_tune::trialPositive(segment) ? "우향" : "좌향");
  h += " · ";
  h += String(auto_tune::trialRepeat(segment));
  h += "회차";
}

void appendPairedSummary(String &h, const auto_tune::StoredState &s) {
  h += "<p class='hint'>완료 ";
  h += String(s.completedSegments);
  h += " / 12구간 · 개별 측정 ";
  h += String(s.completedTrials);
  h += " / 24개 · 목표 송신 120프레임</p>";
  h += s.status == auto_tune::Status::Success ? "<p>새 설정 저장·적용 완료</p>"
                                              : "<p>이번 측정의 새 설정 미적용</p>";
  if (s.error != auto_tune::Error::None) {
    h += "<p>중단: ";
    h += errorText(s.error);
    if (s.trialNumber >= 1 && s.trialNumber <= 12) {
      h += " · ";
      h += String(s.trialNumber);
      h += "구간 · ";
      pairedLabel(h, s.trialNumber - 1);
      h += s.failedMirror == 1 ? " · 운전석" : s.failedMirror == 2 ? " · 보조석" : " · 공통";
    }
    h += "</p>";
  }
  if (s.invalidTuningField) {
    h += "<p>산출값 검증 실패 · 항목 ";
    h += String(s.invalidTuningField);
    h += "</p>";
  }
  if (s.status == auto_tune::Status::Success) {
    double travel = 0;
    for (const auto &t : s.timing)
      travel += t.travelMv;
    char value[48];
    snprintf(value, sizeof(value), "%.3f", travel / 120.0);
    h += "<p>공통 1프레임 이동량 D = ";
    h += value;
    h += "mV · 안정화 대기 ";
    h += String(s.candidate.initialSettleMs);
    h += "ms (24개 산술평균 + 20ms)</p>";
  }
  if (s.trialNumber || s.completedTrials || s.continuousTrials[0].available)
    h += "<p><a href='/auto-tune/details'>24개 개별 측정·송신 시각 보기</a></p>";
}

void appendPairedRow(String &h, const auto_tune::StoredState &s, unsigned i) {
  const auto &r = s.continuousTrials[i];
  const auto &t = s.timing[i];
  h += "<tr><td>";
  h += String(i / 2 + 1);
  h += "구간 · ";
  pairedLabel(h, i / 2);
  h += i % 2 ? " · 보조석" : " · 운전석";
  h += "</td><td>";
  if (!r.available) {
    h += "미측정</td></tr>";
    return;
  }
  h += r.error == auto_tune::Error::None
           ? (t.travelMv > 0 && r.txCount == 5 ? "성공" : "분석 미완료")
           : errorText(r.error);
  h += " · 확인 송신 ";
  h += String(r.txCount);
  h += " / 5회";
  char value[72];
  snprintf(value, sizeof(value), "%.3f / %.3f", t.travelMv, t.leadMv);
  h += "<br>방향 보정 이동량 / 선행정지량 ";
  h += value;
  h += "mV";
  snprintf(value, sizeof(value), "%.3f", t.settleUs / 1000.0);
  h += " · 원시 안정화 ";
  h += value;
  h += "ms";
  h += "<br>초기/최종 ";
  h += String(r.preMv);
  h += " / ";
  h += String(r.finalMv);
  h += "mV · 잡음 ";
  h += String(r.preNoiseMv);
  h += " / ";
  h += String(r.finalNoiseMv);
  h += "mV · 드리프트 ";
  h += String(r.preDriftMv);
  h += " / ";
  h += String(r.finalDriftMv);
  h += "mV<br>표본 ";
  h += String(r.preSamples);
  h += " / ";
  h += String(r.finalSamples);
  h += " · 최대 간격 ";
  h += String(r.maxGapMs);
  h += "ms · 누락 ";
  h += String(r.missingPermille);
  h += "‰ · 관찰 ";
  h += String(r.observationMs);
  h += "ms · 관찰 재시도 ";
  h += String(r.retryCount);
  if (r.retryCount) {
    h += " (";
    h += errorText(r.retryReason);
    h += ")";
  }
  h += " · 통신 재준비 ";
  h += String(t.radioRetries);
  h += "회";
  h += "<br>실제 송신 확인 시각 (부팅 후 µs): ";
  for (unsigned frame = 0; frame < 5; ++frame) {
    if (frame)
      h += ", ";
    if (frame >= r.txCount) {
      h += "—";
      continue;
    }
    snprintf(value, sizeof(value), "%lld", static_cast<long long>(t.txUs[frame]));
    h += value;
  }
  snprintf(value, sizeof(value), "%lld / %lld", static_cast<long long>(t.firstSampleUs),
           static_cast<long long>(t.lastSampleUs));
  h += "<br>분석 센서 자료 시작/끝 (µs): ";
  h += value;
  h += "<br>각 미러의 5번째 송신 시각을 기준으로 분석</td></tr>";
}
}

String autoTuneWebForm(bool saved, bool showDetails) {
  // AP 태스크만 이 양식을 표시한다. 큰 NVS 레코드는 태스크 스택에 올리지 않는다.
  auto &s = webAutoState();
  const bool ok = auto_tune::readState(s);
  String h;
  h.reserve(showDetails ? 3500 : 2100);
  h +=
      "<section class='card hero' id='auto'><div class='section-top'><h2>자동설정</h2><span class='pill'>1회 측정</span></div>";
  h += "<p>미러의 움직임을 측정해 멈춤 위치와 보정 기준을 맞춥니다.</p>";
  if (saved)
    h += "<p class='notice'>예약 상태를 저장했습니다.</p>";
  if (!ok)
    h += "<p>예약 정보를 읽지 못했습니다. 체크를 해제한 채 저장한 뒤 다시 예약해 주세요.</p>";
  if (TEMP_BOOT_DRIVER_AP)
    h +=
        "<p class='notice warning'>현재 자동 AP 부팅 시험 설정이 켜져 있습니다. 이를 해제한 펌웨어로 부팅해야 자동설정 예약이 실행됩니다.</p>";
  if (autoTuneNeedsServiceAp())
    h +=
        "<p>초기 저장 상태를 확인하지 못해 AP로 시작했습니다. 미러 시험은 시작하지 않았습니다.</p>";
  h +=
      "<ol class='steps'><li><strong>중앙에 놓기</strong>양쪽 미러의 상하·좌우</li><li><strong>실행 예약</strong>P 기어 · 양쪽 전원 유지</li><li><strong>재부팅 후 측정</strong>기본 설정 약 1~2분 · 조작 없이 대기</li></ol>";
  h +=
      "<form method='POST' action='/auto-tune' onsubmit=\"return !this.elements['enabled'].checked || confirm('양쪽 미러를 중앙 부근에 놓았나요? 다음 부팅에 P 기어를 확인한 뒤 미러가 자동으로 시험 작동합니다.');\"><label class='choice'>";
  h += "<input type='checkbox' name='enabled' value='1'";
  if (ok && s.armed)
    h += " checked";
  h +=
      "><span>다음 부팅에 자동설정 실행<small>체크하고 예약 적용을 누르면 저장됩니다.</small></span></label><button class='btn btn-primary' type='submit'>예약 적용</button>";
  h +=
      "<p class='hint'>예약 적용 후 아래 ‘지금 재부팅’을 누르세요. 체크 해제 후 적용하면 예약만 취소됩니다.</p></form>";
  if (ok) {
    h += "<div class='result'><p class='result-label'>예약 / 마지막 결과</p><p>";
    if (s.armed)
      h += "다음 부팅 실행이 예약됐습니다.";
    else
      switch (s.status) {
        case auto_tune::Status::Success:
          h += "마지막 시험이 완료됐습니다. 아래 수동 조정에서 저장값을 확인하세요.";
          break;
        case auto_tune::Status::Cancelled:
          h += "마지막 시험이 취소됐습니다.";
          break;
        case auto_tune::Status::Failed:
          h += "마지막 시험을 완료하지 못했습니다.";
          break;
        case auto_tune::Status::Interrupted:
          h += "마지막 시험이 중간에 종료됐습니다. 자동으로 다시 시작하지 않습니다.";
          break;
        case auto_tune::Status::Committing:
          h += "저장 결과 확인이 필요합니다. 재부팅하면 확인합니다.";
          break;
        case auto_tune::Status::Running:
          h += "시험 실행이 시작됐습니다.";
          break;
        default:
          h += "실행 예약이 없습니다.";
          break;
      }
    h += "</p>";
    if (s.format == auto_tune::ResultFormat::Alternating)
      appendPairedSummary(h, s);
    else {
      h += "<p class='hint'>완료 ";
      h += String(s.completedTrials);
      h += (s.completedTrials > 16 || s.trialNumber > 16 || s.pulseTrials[0].preparation.available)
               ? " / 20구간"
               : " / 16구간";
      h += s.status == auto_tune::Status::Success ? " · 실제 조정값 적용 완료</p>"
                                                  : " · 이번 측정의 조정값 미적용</p>";
      if (s.invalidTuningField) {
        h += "<p>";
        switch (s.invalidTuningField) {
          case 1:
            h +=
                "학습 변경량이 0mV입니다. 단일 이동량을 4로 나눈 반올림 결과가 0이 되어 기존 검증 범위를 통과하지 못했습니다.";
            break;
          case 2:
            h += "보정 생략 범위와 2프레임 경계의 순서가 유효하지 않습니다.";
            break;
          case 3:
            h += "평균으로 산출한 안정화 시간이 기존 설정 범위를 벗어났습니다.";
            break;
          case 5:
            h += "최초 추종 생략 범위가 3100mV를 초과했습니다.";
            break;
          case 6:
            h += "2프레임 보정 경계가 3100mV를 초과했습니다.";
            break;
          case 7:
            h += "방향별 미리 멈춤 값이 1500mV를 초과했습니다.";
            break;
          default:
            h += "산출된 제어 변수의 범위 또는 상호 조건이 유효하지 않습니다.";
            break;
        }
        h += "</p>";
      }
      if (s.error != auto_tune::Error::None) {
        h += "<p class='hint'>";
        h += s.error == auto_tune::Error::NoMotion && s.trialNumber >= 17 &&
                     s.pulseTrials[s.trialNumber <= 20 ? s.trialNumber - 17 : 0]
                         .measurement.diagnosticsValid
                 ? "실제 이동 없음"
                 : errorText(s.error);
        if (s.trialNumber >= 1 && s.trialNumber <= 20) {
          const unsigned trial = s.trialNumber - 1;
          const bool vertical = trial >= 16 || trial % 8 < 4;
          h += trial < 8 || trial >= 16 ? " · 운전석" : " · 보조석";
          h += vertical ? " 수직 " : " 수평 ";
          h += vertical ? (trial % 2 ? "상향" : "하향") : (trial % 2 ? "우향" : "좌향");
          h += " · ";
          h += String(trial % 4 / 2 + 1);
          h += "번째";
          h += trial >= 16 ? " · 단일 프레임" : " · 연속 구동";
          if (trial >= 16 && s.pulsePhase)
            h += s.pulsePhase == 1 ? " · 준비" : " · 본측정";
        }
        h += "</p>";
      }
      if (s.status == auto_tune::Status::Success) {
        h += "<p class='hint'>프레임당 이동량 ";
        h += String(s.pulseMv);
        h += "mV · 최초 이동 후 대기 ";
        h += String(s.maxSettleMs);
        h += "ms</p>";
      }
      if (!showDetails && (s.trialNumber >= 17 || s.pulseTrials[0].preparation.available ||
                           s.continuousTrials[0].available)) {
        h += "<p><a href='/auto-tune/details'>시험별 상세 진단 열기</a></p>";
      }
      if (showDetails && (s.trialNumber >= 17 || s.pulseTrials[0].preparation.available)) {
        h += "<details class='advanced'><summary>17~20번째 준비·본측정 비교</summary>";
        h +=
            "<p>초기 1.5초 측정 → 준비 1프레임 → 3초 측정 → 본측정 1프레임 → 3초 측정 순서입니다. 준비 후와 본측정 후의 마지막 0.6초 평균 차이로 본측정 이동량을 구합니다.</p>";
        h +=
            "<p class='hint'>아래는 진단용 측정 자료입니다. 평균·잡음·표준편차·드리프트·표본은 기준 / 최종 순서입니다. 불확실성 경계는 100ms 구간 평균 6개의 변동성과 0.5mV 분해능 여유로 계산합니다. 실제 적용값은 수동 조정 구역에서 확인할 수 있습니다.</p>";
        h +=
            "<p class='hint'>준비 이동량이 작고 본측정 이동량이 반복해서 커지면 방향 전환 유격의 영향이 의심됩니다. 수치는 해당 명령 방향의 이동량이며, 음수는 반대 방향입니다.</p>";
        h +=
            "<table style='width:100%;font-size:13px;text-align:left'><thead><tr><th>운전석 수직</th><th>준비 1회</th><th>본측정 1회</th></tr></thead><tbody>";
        for (unsigned i = 0; i < 4; ++i) {
          h += "<tr><td>";
          h += String(17U + i);
          h += i % 2 ? " 상향 " : " 하향 ";
          h += String(i / 2 + 1);
          h += "번째</td><td>";
          appendPulseReading(h, s.pulseTrials[i].preparation);
          h += "</td><td>";
          appendPulseReading(h, s.pulseTrials[i].measurement);
          h += "</td></tr>";
        }
        h += "</tbody></table></details>";
      }
      if (showDetails && s.continuousTrials[0].available) {
        h +=
            "<details class='advanced'><summary>1~16번째 측정 자료 · 진단용</summary><p class='hint'>추가 구동 없는 측정 재시도(최대 2회). 잡음은 P5~P95 폭이며 실제 적용 설정과 구분됩니다.</p><table style='width:100%;font-size:13px;text-align:left'><thead><tr><th>시험</th><th>측정값과 판정</th></tr></thead><tbody>";
        for (unsigned i = 0; i < 16; ++i) {
          const auto &r = s.continuousTrials[i];
          if (!r.available)
            continue;
          h += "<tr><td>";
          h += String(i + 1);
          h += i < 8 ? " 운전석" : " 보조석";
          h += i % 8 < 4 ? " 수직 " : " 수평 ";
          h += i % 8 < 4 ? (i % 2 ? "상향" : "하향") : (i % 2 ? "우향" : "좌향");
          h += "</td><td>";
          if (r.error != auto_tune::Error::None) {
            h += "실패 · ";
            h += errorText(r.error);
            h += "</td></tr>";
            continue;
          }
          h += "미리 멈춤 ";
          h += String(r.leadMv);
          h += "mV · 안정화 ";
          h += String(r.settleMs);
          h += "ms · 잡음 ";
          h += String(r.noiseMv);
          h += "mV";
          h += "<br>초기/최종 ";
          h += String(r.preMv);
          h += " / ";
          h += String(r.finalMv);
          h += "mV · 잡음 ";
          h += String(r.preNoiseMv);
          h += " / ";
          h += String(r.finalNoiseMv);
          h += "mV · 드리프트 ";
          h += String(r.preDriftMv);
          h += " / ";
          h += String(r.finalDriftMv);
          h += "mV";
          h += "<br>이동량 ";
          h += String(r.travelMv);
          h += "mV · 마지막 송신 전압 ";
          h += String(r.txMv);
          h += "mV · 마지막 구간 ";
          h += String(r.lastIntervalMv);
          h += "mV · 최대 반동 ";
          h += String(r.maxReverseMv);
          h += "mV";
          h += "<br>표본 ";
          h += String(r.preSamples);
          h += " / ";
          h += String(r.finalSamples);
          h += " · 최대 간격 ";
          h += String(r.maxGapMs);
          h += "ms · 누락 ";
          h += String(r.missingPermille);
          h += "‰";
          h += "<br>이동 판정 최소 ";
          h += String(r.motionThresholdMv);
          h += "mV · 안정화 범위 ±";
          h += String(r.settleBandMv);
          h += "mV · 200ms 이상 유지, 이후 이탈 없음";
          h += "<br>확인 송신 ";
          h += String(r.txCount);
          h += "회 · 관찰 ";
          h += String(r.observationMs);
          h += "ms · 재시도 ";
          h += String(r.retryCount);
          h += "회";
          if (r.retryCount) {
            h += " · 재시도 원인: ";
            h += errorText(r.retryReason);
          }
          h += "<br>판정: ";
          h += r.error == auto_tune::Error::None ? "성공" : errorText(r.error);
          h += "</td></tr>";
        }
        h += "</tbody></table></details>";
      }
    }
    h += "</div>";
  }
  appendStartFailure(h);
  h +=
      "<p class='hint'>완료한 구간의 측정값과 실패 항목의 사유를 저장합니다. 전체 시험 성공 시 제어 설정을 적용하고 이전 학습 보정을 초기화합니다. 최초 P 확인 후 기어 수신 공백은 허용하며, P 이외 기어 수신·새 조작·통신 이상·과열 시 중단합니다.</p></section>";
  return h;
}

void mirrorWebSendFaultLog(WebServer &server) {
  fault_log::History history{};
  const bool ok = fault_log::load(history);
  String h = htmlHead("작동 이벤트 로그");
  h +=
      "<main class='wrap'><section class='card'><h2>작동 이벤트 로그</h2><p><a href='/'>설정으로 돌아가기</a></p>";
  if (!ok)
    h += "<p>저장된 로그를 읽지 못했습니다.</p>";
  else if (!history.count)
    h += "<p>기록된 제어 오류가 없습니다.</p>";
  else {
    const char *reasons[] = {"알 수 없는 오류",
                             "Active 응답 확인 실패",
                             "센서 준비 시간 초과",
                             "미러 이동 시간 초과",
                             "추가보정 CAN 송신 실패",
                             "안정화 후 센서 무효",
                             "후진 위치 저장 실패",
                             "수동 조정 위치 저장 실패",
                             "기어 미확인 중 이동 시간 초과",
                             "보조석 Active 응답(ACK) 대기 시간 초과",
                             "Active 응답 후 보조석 새 센서값 대기 시간 초과",
                             "후진 준비 중 보조석 새 센서값 대기 시간 초과",
                             "CAN BUS-OFF 발생",
                             "CAN BUS-OFF 복구 완료",
                             "CAN BUS-OFF 복구 실패",
                             "추가보정 재판정 후 이동 완료",
                             "추가보정 복구 한도 초과",
                             "레버 재선택으로 자동 이동 재시도",
                             "CAN 복구 대기 시간 초과",
                             "추가보정 CAN 재시도 실패"};
    const char *stages[] = {"대기",        "수직 이동", "수직 안정화", "수평 이동",
                            "수평 안정화", "완료",      "오류"};
    h += "<p>최근 오류부터 최대 10건 · 시각은 해당 부팅 후 경과 시간입니다.</p><ol>";
    for (unsigned i = 0; i < history.count; ++i) {
      const auto &e = history.entries[i];
      const unsigned reason = static_cast<unsigned>(e.reason);
      h += "<li><strong>";
      h += reasons[reason < sizeof(reasons) / sizeof(*reasons) ? reason : 0];
      h += "</strong> · ";
      h += String(e.uptimeMs);
      h += "ms · 기어 ";
      h += e.gear == GEAR_STATE_PARK      ? "P"
           : e.gear == GEAR_STATE_DRIVE   ? "D"
           : e.gear == GEAR_STATE_REVERSE ? "R"
           : e.gear == GEAR_STATE_NEUTRAL ? "N"
                                          : "미확인";
      h += e.profile == 0 ? " · P1" : e.profile == 1 ? " · P2" : " · 프로필 미선택";
      h += " · ";
      h += e.stage < sizeof(stages) / sizeof(*stages) ? stages[e.stage] : "단계 미확인";
      h += " · 레버값 ";
      h += String(e.lever);
      if ((e.reason == fault_log::Reason::CorrectionTx ||
           e.reason == fault_log::Reason::CorrectionRetryFailed) && e.txDetail[0]) {
        char detail[96];
        snprintf(detail, sizeof(detail), " · %s 명령 0x%02X · CAN 반환 코드 %ld",
                 e.txDetail[0] == 1 ? "운전석" : "보조석", static_cast<unsigned>(e.txDetail[1]),
                 static_cast<long>(history.txErrors[i]));
        h += detail;
      }
      if (e.reason == fault_log::Reason::BusOff) {
        uint32_t counters = static_cast<uint32_t>(history.txErrors[i]);
        h += " · 발생 횟수 ";
        h += String(static_cast<unsigned>(e.txDetail[0]));
        if (e.txDetail[0] == 255) h += "+";
        if (counters != UINT32_MAX) {
          h += " · TX/RX 오류 카운터 ";
          h += String(counters >> 16);
          h += "/";
          h += String(counters & 0xffffU);
          h += " · TX 누적 실패 ";
          h += String(static_cast<unsigned>(e.txDetail[1]));
          if (e.txDetail[1] == 255) h += "+";
        }
      } else if (e.reason == fault_log::Reason::BusRecovered) {
        h += " · 복구 소요 ";
        h += String(history.txErrors[i]);
        h += "ms";
      } else if (e.reason == fault_log::Reason::BusRecoveryFailed) {
        h += " · CAN 반환 코드 ";
        h += String(history.txErrors[i]);
      }
      if (e.remoteFault)
        h += " · 보조석 통신 관련";
      h += "</li>";
    }
    h += "</ol>";
  }
  h += "</section></main></body></html>";
  server.sendHeader("Cache-Control", "no-store");
  server.send(ok ? 200 : 500, "text/html; charset=utf-8", h);
}

void autoTuneWebSendDetails(WebServer &server) {
  auto &s = webAutoState();
  const bool paired = auto_tune::readState(s) && s.format == auto_tune::ResultFormat::Alternating;
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", htmlHead("자동설정 상세 진단"));
  server.sendContent("<main class='wrap'><p><a href='/#auto'>설정으로 돌아가기</a></p>");
  server.sendContent(autoTuneWebForm(false, !paired));
  if (paired) {
    server.sendContent(
        "<section class='card'><h2>좌우 교대 시험 · 24개 개별 결과</h2><p>수직 하향→상향 3회 후 수평 좌향→우향 3회. 같은 방향으로 좌우 각각 5프레임을 교대 송신합니다. 반복마다 마지막 송신 미러를 교대합니다. 방향별 선행정지량은 3회 평균, 공통 안정화 시간은 24개 산술평균 + 20ms입니다.</p><table><thead><tr><th>구간·방향·회차·미러</th><th>개별 측정·실제 송신</th></tr></thead><tbody>");
    for (unsigned i = 0; i < auto_tune::RESULT_COUNT; ++i) {
      String row;
      row.reserve(1300);
      appendPairedRow(row, s, i);
      server.sendContent(row);
    }
    server.sendContent("</tbody></table></section>");
  }
  server.sendContent("</main></body></html>");
  server.sendContent("");
}

void autoTuneWebSave(WebServer &server) {
  if (server.hasArg("enabled") && server.arg("enabled") != "1") {
    server.send(400, "text/plain; charset=utf-8", "잘못된 예약 값입니다.");
    return;
  }
  if (!auto_tune::setArmed(server.hasArg("enabled"))) {
    server.send(500, "text/plain; charset=utf-8",
                "예약을 저장하지 못했습니다. 체크 해제로 저장한 뒤 다시 시도해 주세요.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?auto_saved=1#auto", true);
  server.send(303, "text/plain", "");
}

// 4. 전체 페이지와 장치 설정 요청
void mirrorWebSendUpdateResult(WebServer &server, bool ok, uint32_t firmwareBytes) {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Connection", "close");

  String html = htmlHead("5N Auto Mirror OTA 결과");
  html += "<h1>5N Auto Mirror</h1>";
  html += "<div class='card'><div class='status'>";
  html += ok ? "<div class='icon ok'>✓</div>" : "<div class='icon bad'>!</div>";
  html += "<div><p class='big'>";
  html += ok ? "업데이트 성공" : "업데이트 실패";
  html += "</p><div class='mono' style='margin-top:6px;'>전송 바이트: ";
  html += String(firmwareBytes);
  html += " bytes<br>";
  html += ok ? "잠시 후 장치가 재부팅됩니다." : "파일과 전원을 확인 후 다시 시도하세요.";
  html += "</div></div></div></div>";

  if (!ok) {
    html += "<div class='card'><form method='GET' action='/' style='margin:0;'>";
    html += "<button class='btn btn-ghost' type='submit'>다시 시도</button>";
    html += "</form></div>";
  }

  html += htmlFoot();
  server.send(ok ? 200 : 500, "text/html; charset=utf-8", html);
}

void mirrorWebSendRoot(WebServer &server, uint32_t remainingSeconds) {
  server.sendHeader("Cache-Control", "no-store");

  String html = htmlHead("5N Auto Mirror 설정");
  html +=
      "<header class='page-header'><div class='connection'><span><span class='connection-dot'></span>";
  html += AP_OTA_SSID;
  html += "</span><span>자동 재부팅 <strong id='restartCountdown'>";
  html += String(remainingSeconds);
  html +=
      "초</strong></span></div><div class='eyebrow'>5N AUTO MIRROR</div><h1>미러 설정</h1><p>자동으로 맞추고, 필요할 때 세부 조정하세요.</p></header>";
  if (server.hasArg("tuning_saved"))
    html += "<p class='notice'>조정값을 저장했습니다. 재부팅하면 적용됩니다.</p>";
  if (server.hasArg("tuning_reset"))
    html +=
        "<p class='notice'>움직임 조정값과 학습 기준을 기본값으로 저장했습니다. 재부팅하면 적용됩니다. 학습 보정 기록과 저장 위치는 유지됩니다.</p>";
  if (server.hasArg("learning_reset"))
    html +=
        "<p class='notice'>저장된 학습값을 초기화했습니다. 재부팅하면 적용됩니다. 움직임 조정값과 저장 위치는 유지됩니다.</p>";
  if (server.hasArg("positions_reset"))
    html +=
        "<p class='notice'>P1·P2의 복귀·후진 위치를 모두 1.2V로 초기화했습니다. 운전석·보조석의 수평·수직 전체에 적용되며, 재부팅 후 새 목표로 사용합니다.</p>";
  html += "<p><a class='btn' href='/operation-events'>작동 이벤트 로그</a></p>";
  html += autoTuneWebForm(server.hasArg("auto_saved"));
  html +=
      "<div class='reboot-bar'><div><p>저장한 설정 적용</p><small>예약이 있으면 재부팅 후 자동 측정합니다.</small></div><form method='POST' action='/restart'><button id='restartButton' class='btn btn-secondary' type='submit'>지금 재부팅</button></form></div>";
  html += "<p class='group-label'>세부 설정</p>";
  html +=
      "<details class='card fold' id='positions'><summary><span><span class='fold-title'>저장 위치 초기화</span><span class='fold-meta'>P1·P2 · 복귀·후진 · 모든 위치값 1.2V</span></span></summary><div class='fold-body'>";
  html +=
      "<p>두 프로필의 운전석·보조석 복귀 위치와 후진 위치를 수평·수직 모두 1.2V(1200mV)로 덮어씁니다.</p>";
  html +=
      "<p class='hint'>초기화 버튼은 목표값을 저장합니다. 실제 미러 이동은 재부팅 후 자동 제어 시 이루어집니다. 움직임 조정값과 자동 멈춤 학습 기록은 유지합니다.</p>";
  html +=
      "<form method='POST' action='/positions/reset' onsubmit=\"return confirm('P1·P2의 양쪽 미러 복귀·후진 위치를 수평·수직 모두 1.2V로 초기화할까요?');\"><button class='btn btn-secondary' type='submit'>모든 위치값 1.2V로 초기화</button></form></div></details>";
  html += mirrorTuningWebForm();
  bool learningEnabled = false;
  const bool learningSettingOk = leadStopLearningReadEnabledSetting(learningEnabled);
  MirrorTuning learningTuning{};
  const bool criteriaOk = mirrorTuningReadStored(learningTuning);
  html +=
      "<details class='card fold' id='learning'><summary><span><span class='fold-title'>자동 멈춤 학습</span><span class='fold-meta'>";
  html += !learningSettingOk ? "설정 읽기 오류" : (learningEnabled ? "켜짐" : "꺼짐");
  html += " · 지나침 ";
  html += String(learningTuning.overshootMv);
  html += "mV · 미달 ";
  html += String(learningTuning.undershootMv);
  html += criteriaOk ? "mV" : "mV (기본값 표시)";
  html += "</span></span></summary><div class='fold-body'>";
  if (server.hasArg("learning_saved")) {
    html += "<p>설정을 저장했습니다. 재부팅 후 적용됩니다.</p>";
  }
  if (!learningSettingOk) {
    html += "<p>저장된 설정을 읽지 못했습니다. 다시 저장해 주세요.</p>";
  }
  html += "<form method='POST' action='/learning'><label class='choice'>";
  html += "<input type='checkbox' name='learning_enabled' value='1'";
  if (learningEnabled)
    html += " checked";
  html += "> 자동 학습 켜기</label>";
  html +=
      "<p>체크 해제 시 학습 기록과 학습 보정값을 사용하지 않습니다. 기존 기록은 보존됩니다.</p>";
  html += "<button class='btn btn-secondary' type='submit'>학습 켜짐 설정 저장</button>";
  html += "<p>저장 후 위 재부팅 버튼을 눌러 적용하세요.</p></form>";
  html += mirrorLearningCriteriaWebForm(server.hasArg("criteria_saved"));
  LeadStopLearningStoredSnapshot learned{};
  const bool learnedOk = leadStopLearningReadStoredSnapshot(learned);
  html += "<details class='advanced'><summary>저장된 학습 보정값 보기</summary>";
  html +=
      "<p class='hint'>단위: mV · P1/P2 공유 · 학습 OFF에서도 저장값을 표시합니다. 기록이 없으면 0입니다.</p>";
  if (!learnedOk)
    html += "<p>일부 학습값을 읽지 못했습니다. 해당 항목은 읽기 오류로 표시합니다.</p>";
  html += "<table style='width:100%;border-collapse:collapse;font-size:14px;text-align:left;'>";
  html +=
      "<thead><tr><th style='padding:8px 0;'>위치</th><th>전압 증가</th><th>전압 감소</th></tr></thead><tbody>";
  const char *const positions[] = {"운전석 수평", "운전석 수직", "보조석 수평", "보조석 수직"};
  for (uint8_t row = 0; row < 4; ++row) {
    html += "<tr><td style='padding:8px 0;border-top:1px solid var(--line);'>";
    html += positions[row];
    html += "</td>";
    for (uint8_t direction = 0; direction < 2; ++direction) {
      const uint8_t index = row * 2 + direction;
      html += "<td style='border-top:1px solid var(--line);'>";
      if (!learned.valid[index]) {
        html += "읽기 오류";
      } else {
        if (learned.adjustmentMv[index] > 0)
          html += "+";
        html += String(static_cast<long>(learned.adjustmentMv[index]));
      }
      html += "</td>";
    }
    html += "</tr>";
  }
  html +=
      "</tbody></table></details><details class='advanced reset-area'><summary>학습값을 지우고 다시 시작하기</summary><p>학습으로 쌓인 보정값과 연속 판정 횟수만 초기화합니다. 학습 켜짐 설정·움직임 조정값·저장 위치는 유지합니다.</p>";
  html +=
      "<form method='POST' action='/learning/reset' onsubmit=\"return confirm('학습값을 모두 0으로 초기화할까요? 움직임 조정값과 저장 위치는 유지됩니다.');\"><button class='btn btn-ghost' type='submit'>학습값만 초기화</button></form></details></div></details>";
  html +=
      "<p class='group-label'>장치 관리</p><details class='card fold' id='device'><summary><span><span class='fold-title'>펌웨어 업데이트</span><span class='fold-meta'>새 펌웨어 파일을 설치할 때 사용하세요.</span></span></summary><div class='fold-body'>";
  html += "<div id='firmware'><h3>펌웨어 업데이트</h3>";
  html += "<p>업데이트 중에는 차량 전원을 끄지 마세요.</p>";
  html += "<form id='fwForm' method='POST' action='/update' enctype='multipart/form-data'>";
  html += "<label for='fwFile'>펌웨어 파일 선택</label>";
  html +=
      "<input id='fwFile' type='file' name='update' accept='.bin,application/octet-stream' required>";
  html +=
      "<div style='margin-top:10px;'><button id='fwButton' class='btn btn-secondary' type='submit'>업데이트</button></div>";
  html +=
      "<div id='fwProgress' class='progress'><span class='spin'></span>펌웨어 업로드 중...<br>완료되면 결과 화면으로 이동합니다.</div>";
  html +=
      "<div class='hint'>PlatformIO에서 생성된 firmware.bin 파일을 선택하세요. 성공 시 자동 재부팅됩니다.</div>";
  html += "</form></div>";
  html +=
      "</div></details><details class='card fold'><summary>운전석 설정 초기화</summary><div class='fold-body'>";
  html += "<p class='hint'>펌웨어를 유지하고 운전석 보드에 저장된 설정을 모두 지웁니다.</p>";
  html += "<a class='btn btn-ghost' href='/nvs-reset'>초기화 확인 화면 열기</a></div></details>";
  html += "<p class='page-foot'>설정은 저장 후 재부팅하면 적용됩니다.</p>";
  // file input을 disable하면 브라우저가 multipart 요청에서 파일을 제외할 수
  // 있으므로 submit 버튼만 잠그고 선택된 파일 input은 그대로 유지한다.
  if (server.hasArg("tuning_saved") || server.hasArg("tuning_reset"))
    html += "<script>document.getElementById('tuning').open=true;</script>";
  if (server.hasArg("positions_reset"))
    html += "<script>document.getElementById('positions').open=true;</script>";
  if (server.hasArg("learning_saved") || server.hasArg("learning_reset") ||
      server.hasArg("criteria_saved"))
    html += "<script>document.getElementById('learning').open=true;</script>";
  html += "<script>";
  html +=
      "function revealHash(){const el=document.getElementById(location.hash.slice(1));if(!el)return;let p=el;while(p){if(p.tagName==='DETAILS')p.open=true;p=p.parentElement;}el.scrollIntoView();}window.addEventListener('hashchange',revealHash);if(location.hash)revealHash();";
  html += "let remain=" + String(remainingSeconds) + ";";
  html += "const cd=document.getElementById('restartCountdown');";
  html +=
      "function drawTime(){const m=Math.floor(remain/60),s=remain%60;cd.textContent=m+':'+String(s).padStart(2,'0');}";
  html += "drawTime();setInterval(function(){if(remain>0){remain--;drawTime();}},1000);";
  html += "document.getElementById('fwForm').addEventListener('submit',function(){";
  html += "document.getElementById('fwButton').disabled=true;";
  html += "document.getElementById('restartButton').disabled=true;";
  html += "document.getElementById('fwProgress').style.display='block';";
  html += "cd.textContent='업로드 중';});";
  html += "</script>";
  html += htmlFoot();

  server.send(200, "text/html; charset=utf-8", html);
}

void mirrorWebSendRestart(WebServer &server) {
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Connection", "close");

  String html = htmlHead("5N Auto Mirror 재부팅");
  html += "<h1>5N Auto Mirror</h1>";
  html += "<div class='card'><div class='status'>";
  html += "<div class='icon ok'>✓</div>";
  html += "<div><p class='big'>재부팅을 시작합니다</p>";
  html += "<div class='mono' style='margin-top:6px;'>잠시 후 운전석 보드가 다시 시작됩니다.</div>";
  html += "</div></div></div>";
  html += htmlFoot();
  server.send(200, "text/html; charset=utf-8", html);
}

void mirrorWebSaveLearning(WebServer &server) {
  if (server.hasArg("learning_enabled") && server.arg("learning_enabled") != "1") {
    server.send(400, "text/plain; charset=utf-8", "잘못된 학습 설정입니다.");
    return;
  }
  const bool enabled = server.hasArg("learning_enabled");
  if (!leadStopLearningSaveEnabledSetting(enabled)) {
    server.send(500, "text/plain; charset=utf-8",
                "설정을 저장하지 못했습니다. 기존 설정을 확인하고 다시 시도하세요.");
    return;
  }
  // AP에서는 저장만 한다. 현재 실행 중 학습 상태는 바꾸지 않는다.
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?learning_saved=1", true);
  server.send(303, "text/plain", "");
}

void mirrorWebRestoreDefaults(WebServer &server) {
  if (!mirrorTuningRestoreDefaults()) {
    server.send(500, "text/plain; charset=utf-8",
                "기본값을 저장하지 못했습니다. 다시 시도해 주세요.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?tuning_reset=1", true);
  server.send(303, "text/plain", "");
}

void mirrorWebResetLearning(WebServer &server) {
  if (!leadStopLearningResetStored()) {
    server.send(500, "text/plain; charset=utf-8",
                "학습값을 초기화하지 못했습니다. 다시 시도해 주세요.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?learning_reset=1", true);
  server.send(303, "text/plain", "");
}

void mirrorWebResetPositions(WebServer &server) {
  if (!mirrorPositionStorageResetAll()) {
    server.send(
        500, "text/plain; charset=utf-8",
        "위치값 초기화를 완료하지 못했습니다. 일부 위치값이 변경됐을 수 있습니다. AP 설정 화면으로 돌아가 초기화를 다시 시도해 주세요.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("Location", "/?positions_reset=1#positions", true);
  server.send(303, "text/plain", "");
}
