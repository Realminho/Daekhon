(function () {
  "use strict";
  var cfg = window.SeerCameraSelectionConfig || {};
  var preview = document.getElementById("dock-preview-target-mode");
  var saveTarget = document.getElementById("dock-save-target-mode");
  var live = document.getElementById("dock-live-mode");
  var saveForm = document.getElementById("dock-marker-save-form");
  var saveButton = document.getElementById("dock-marker-save-button");
  var storageKey = "seer-camera-selection-v27:" + String(cfg.robot || "");
  var queue = Promise.resolve(), generation = 0, saveBusy = false, lastStatus = null;
  var previewGeneration = 0, previewCommitPending = false, waitingRevision = null;
  var previousReference = null;
  if (!preview || !saveTarget || !live) return;

  function text(id, value) { var e = document.getElementById(id); if (e) e.textContent = value; }
  function valid(select, value) { return Array.from(select.options).some(function (o) { return o.value === value; }); }
  function remember(pending) {
    try { localStorage.setItem(storageKey, JSON.stringify({preview: preview.value, live: live.value, pending: pending})); } catch (_) {}
  }
  function label(select) { return select.options[select.selectedIndex].textContent; }
  function age(value) { return value !== null && value !== undefined && value !== "" && Number.isFinite(Number(value)) && Number(value) >= 0 && Number(value) <= 1.5; }
  function update(status) {
    lastStatus = status || {};
    var current = lastStatus.status === "running" && lastStatus.run_mode === "PREVIEW";
    var matched = current && !previewCommitPending && lastStatus.marker_target_mode === preview.value &&
      !lastStatus.preview_target_switch_pending && lastStatus.telemetry_source === "preview-frame" && age(lastStatus.frame_age_sec) &&
      (waitingRevision === null || waitingRevision === lastStatus.preview_selection_revision);
    var capture = lastStatus.marker_target_capture || {};
    var ready = matched && saveTarget.value === preview.value && age(lastStatus.age_sec) &&
      lastStatus.marker_target_frame_valid && !lastStatus.tag_display_held && capture.stable;
    if (matched) waitingRevision = null;
    if (saveButton) saveButton.disabled = saveBusy || !ready;
    text("dock-preview-target-active", matched ? "현재 미리보기: " + label(preview) :
      current ? "정답 전환 대기: " + label(preview) : "선택됨: " + label(preview) + " · 미리보기를 시작하세요");
    text("dock-marker-save-ready", ready ? "선택한 방식으로 저장 가능" :
      !matched ? "선택한 방식의 현재 미리보기 확인 후 저장할 수 있습니다" : "현재 마커의 안정된 정답 후보를 기다리는 중입니다");
    var readout = document.getElementById("dock-preview-reference");
    if (readout) {
      readout.hidden = !current;
      var saved = lastStatus.marker_target_saved;
      readout.textContent = !matched ? label(preview) + " · 새 미리보기 프레임 대기" :
        label(preview) + (saved ? " · 보라색 정답 X " + (saved.x_m * 1000).toFixed(2) +
          " mm / Z " + (saved.z_m * 1000).toFixed(2) + " mm / 각도 " + Number(saved.yaw_deg).toFixed(3) + "°" : " · 저장된 정답 없음");
      if (matched) {
        var reference = JSON.stringify([lastStatus.session_id, preview.value, saved]);
        if (previousReference !== null && reference !== previousReference && window.SeerCameraSelection.onReferenceChanged) {
          window.SeerCameraSelection.onReferenceChanged();
        }
        previousReference = reference;
      }
    }
  }
  function commit(includePreview) {
    var mine = ++generation;
    var body = new URLSearchParams({csrf_token: cfg.csrf, robot: cfg.robot, live_dock_mode: live.value});
    if (includePreview) {
      body.set("preview_target_mode", preview.value);
      previewGeneration = mine;
      previewCommitPending = true;
      update(lastStatus);
    }
    remember(true);
    queue = queue.catch(function () {}).then(function () {
      return fetch(cfg.url, {method: "POST", credentials: "same-origin", cache: "no-store",
        headers: {"Content-Type": "application/x-www-form-urlencoded;charset=UTF-8"}, body: body.toString()});
    }).then(function (response) {
      if (!response.ok) throw new Error("선택 저장 HTTP " + response.status);
      return response.json();
    }).then(function (data) {
      if (!data.ok) throw new Error(data.error || "카메라 선택 저장 실패");
      if (includePreview && mine === previewGeneration) {
        waitingRevision = data.selection.preview_revision;
        previewCommitPending = false;
        update(lastStatus);
      }
      if (mine === generation) { remember(false); text("dock-selection-result", "카메라 선택 저장됨 · 새로고침 후에도 유지됩니다"); }
    }).catch(function (error) {
      text("dock-selection-result", "선택 저장 실패: " + String(error.message || error) + " · 다시 선택하거나 시작 버튼을 누르세요");
      throw error;
    });
    queue.catch(function () {});
    return queue;
  }
  function choose(value) {
    preview.value = saveTarget.value = value;
    commit(true).catch(function () {});
  }
  preview.addEventListener("change", function () { choose(preview.value); });
  saveTarget.addEventListener("change", function () { choose(saveTarget.value); });
  live.addEventListener("change", function () { commit(previewCommitPending).catch(function () {}); });
  saveTarget.value = preview.value;
  try {
    var pending = JSON.parse(localStorage.getItem(storageKey) || "null");
    if (pending && pending.pending && valid(preview, pending.preview) && valid(live, pending.live)) {
      preview.value = saveTarget.value = pending.preview; live.value = pending.live;
      commit(true).catch(function () {});
    }
  } catch (_) {}
  if (saveForm) saveForm.addEventListener("submit", function (event) {
    event.preventDefault();
    if (saveBusy || (saveButton && saveButton.disabled)) return;
    var body = new URLSearchParams(new FormData(saveForm));
    var targetMode = saveTarget.value;
    body.set("marker_target_mode", targetMode);
    body.set("preview_session_id", lastStatus.session_id || "");
    body.set("preview_selection_revision", lastStatus.preview_selection_revision || "");
    saveBusy = true; if (saveButton) saveButton.disabled = true;
    text("dock-marker-save-result", "선택한 방식의 정답 저장 중…");
    fetch(saveForm.action, {method: "POST", body: body.toString(), credentials: "same-origin", cache: "no-store",
      headers: {"Accept": "application/json", "Content-Type": "application/x-www-form-urlencoded;charset=UTF-8"}})
    .then(async function (response) {
      var data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.error || "HTTP " + response.status);
      if (data.mode !== targetMode) throw new Error("저장 응답에서 선택한 방식을 확인할 수 없습니다");
      text("dock-marker-saved-" + targetMode, data.saved_text);
      text("dock-marker-save-result", data.message);
    }).catch(function (error) { text("dock-marker-save-result", "정답 저장 실패: " + String(error.message || error)); })
      .finally(function () { saveBusy = false; update(lastStatus); });
  });
  window.SeerCameraSelection = {
    update: update,
    beforePreview: function () {
      var pendingGeneration = previewGeneration;
      return queue.catch(function () {}).then(function () {
        if (pendingGeneration === previewGeneration) {
          waitingRevision = null;
          previewCommitPending = false;
          update({});
        }
      });
    }
  };
  update({});
})();
