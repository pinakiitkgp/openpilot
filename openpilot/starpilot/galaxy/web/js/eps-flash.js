import { reactive } from "../vendor/vue/vue.esm-browser.js"
import { GxNotice } from "./notice.js"

// Front end for eps_tools/flash_worker.py. The worker owns the flash; this page lists images, starts the worker,
// relays button presses and shows its status. Closing the page never stops a flash.

const PHASES = [
  { label: "Prepare", states: ["waiting_for_panda"] },
  { label: "Accessory", states: ["await_accessory"] },
  { label: "Find EPS", states: ["probing", "choose_bus"] },
  { label: "Dry run", states: ["await_dry_run", "dry_run", "seed_locked"] },
  { label: "Confirm", states: ["await_confirm"] },
  { label: "Flash", states: ["flashing"] },
  { label: "Done", states: ["flash_ok", "flash_failed", "diag", "error", "finished"] },
]
const RESULT = {
  running: ["In progress", "running"], ok: ["Passed", "ok"], failed: ["Failed", "failed"],
  locked: ["Waiting on EPS", "warn"], aborted: ["Stopped", "muted"],
}
const STEP_ICON = {
  pending: "bi-circle", done: "bi-check-circle-fill", failed: "bi-x-circle-fill", warn: "bi-exclamation-circle-fill",
  skipped: "bi-dash-circle", stopped: "bi-stop-circle",
}
const CONFIRM_WORD = "FLASH"

export function formatSeconds(seconds) {
  if (seconds === null || seconds === undefined || seconds < 1) return ""
  return seconds < 60 ? `${Math.round(seconds)}s` : `${Math.floor(seconds / 60)}m ${Math.round(seconds % 60)}s`
}

export function formatBytes(bytes) {
  if (!bytes) return "0 KB"
  return bytes >= 1024 * 1024 ? `${(bytes / 1024 / 1024).toFixed(2)} MB` : `${Math.round(bytes / 1024)} KB`
}

export const EpsFlashPage = {
  name: "EpsFlashPage",
  props: { mode: String, unauthorized: Function },
  components: { GxNotice },
  setup() {
    return {
      state: reactive({ data: null, error: "", notice: "", noticeTone: "info", busy: false, uploading: false,
        selected: "", showAll: false, carOff: false, acceptMismatch: false, showLog: false, dismissed: false }),
      timer: null, alive: false, generation: 0,
    }
  },
  mounted() { if (this.mode === "local") { this.alive = true; this.load() } },
  beforeUnmount() { this.alive = false; this.generation++; clearTimeout(this.timer) },
  computed: {
    data() { return this.state.data },
    worker() { return this.data?.worker?.status || null },
    active() { return !!this.data?.worker?.active },
    phase() { return this.worker?.state || "" },
    runs() { return Array.isArray(this.worker?.runs) ? this.worker.runs : [] },
    latestRun() { return this.runs[this.runs.length - 1] || null },
    earlierRuns() { return this.runs.slice(0, -1).reverse() },
    showRun() { return this.active || (!this.state.dismissed && this.worker !== null) },
    phaseIndex() { return PHASES.findIndex(phase => phase.states.includes(this.phase)) },
    images() { return this.data?.images || [] },
    matching() { return this.images.filter(image => image.matches) },
    visibleImages() { return this.state.showAll || !this.matching.length ? this.images : this.matching },
    selectedImage() { return this.images.find(image => image.id === this.state.selected) || null },
    canStart() {
      const image = this.selectedImage
      return !!(image && image.flashable && this.data.local && this.data.parked && this.state.carOff && !this.state.busy &&
        (image.matches || this.state.acceptMismatch))
    },
    logText() { return (this.worker?.log || []).join("\n") },
    phases() { return PHASES },
    dryRunLabel() { return { ok: 'Passed', failed: 'Failed', skipped: 'Skipped' }[this.worker?.dry_run] || 'Not run' },
  },
  watch: {
    logText() { this.$nextTick(() => { const log = this.$refs.log; if (log) log.scrollTop = log.scrollHeight }) },
  },
  methods: {
    async request(path, options = {}) {
      const response = await fetch(path, { credentials: "same-origin", cache: "no-store", ...options })
      if (response.status === 401) this.unauthorized?.()
      let result = {}
      try { result = await response.json() } catch { }
      if (!response.ok) throw new Error(result.error || "The EPS flasher is unavailable")
      return result
    },
    async load() {
      clearTimeout(this.timer)
      const generation = ++this.generation
      try {
        const result = await this.request("./api/eps-flash")
        if (!this.alive || generation !== this.generation) return
        if (result?.version === 1 && Array.isArray(result.images)) {
          const wasActive = this.active
          this.state.data = result
          this.state.error = ""
          if (!result.images.some(image => image.id === this.state.selected)) this.state.selected = ""
          if (!wasActive && result.worker?.active) this.state.dismissed = false
        }
      } catch (error) {
        if (this.alive && generation === this.generation) this.state.error = error.message
      }
      if (this.alive && generation === this.generation) this.timer = setTimeout(() => this.load(), this.active ? 700 : 3000)
    },
    tell(message, tone = "danger") { this.state.notice = message; this.state.noticeTone = tone },
    async post(path, payload) {
      if (this.state.busy) return null
      this.state.busy = true
      this.state.notice = ""
      try {
        return await this.request(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload) })
      } catch (error) {
        this.tell(error.message)
        return null
      } finally {
        this.state.busy = false
        if (this.alive) setTimeout(() => this.load(), 200)
      }
    },
    select(image) { this.state.selected = image.id; this.state.acceptMismatch = false },
    async start() {
      if (!this.canStart) return
      const result = await this.post("./api/eps-flash/start", { image: this.state.selected, acceptMismatch: this.state.acceptMismatch })
      if (result) { this.state.carOff = false; this.state.dismissed = false; this.state.showLog = false }
    },
    allowed(action) { return (this.worker?.allowed || []).includes(action) },
    send(action, args = undefined) { return this.post("./api/eps-flash/command", args ? { action, args } : { action }) },
    sendFlash(action) { this.send(action, { confirm: CONFIRM_WORD }) },
    busChoices() {
      const found = this.worker?.buses_found || []
      return found.length > 1 ? found : [0, 1]
    },
    async upload(event) {
      const file = event.target.files?.[0]
      event.target.value = ""
      if (!file || this.state.uploading) return
      this.state.uploading = true
      this.state.notice = ""
      try {
        const result = await this.request("./api/eps-flash/upload", {
          method: "POST", headers: { "Content-Type": "application/octet-stream", "X-File-Name": file.name }, body: file })
        this.tell(`Uploaded ${result.name}`, "success")
        await this.load()
        this.state.selected = result.id
        this.state.showAll = true
      } catch (error) {
        this.tell(error.message)
      } finally {
        this.state.uploading = false
      }
    },
    phaseClass(index) {
      return index < this.phaseIndex ? "gx-eps-phase--done" : index === this.phaseIndex ? "gx-eps-phase--now" : ""
    },
    runTitle(run) {
      const name = run.kind === "flash" ? "Flash" : "Dry run"
      return run.attempt > 1 ? `${name} #${run.attempt}` : name
    },
    resultLabel(run) {
      const [text] = RESULT[run.result] || RESULT.running
      return run.kind === "flash" && run.result === "ok" ? "Flashed" : text
    },
    resultTone(run) { return (RESULT[run.result] || RESULT.running)[1] },
    stepIcon(step) { return STEP_ICON[step.state] || STEP_ICON.pending },
    stepPercent(step) { return step.progress?.total ? Math.floor(step.progress.done / step.progress.total * 100) : 0 },
    stepDetail(step) {
      const showPercent = step.state === "active" && step.progress?.total
      return showPercent ? `${step.detail} · ${this.stepPercent(step)}%` : step.detail
    },
    unreached(step, run) { return step.state === "pending" && run.result !== "running" },
    formatSeconds, formatBytes,
  },
  template: `<div class="gx-view gx-eps">
    <header class="gx-settings__header gx-page-header"><div><h2>EPS Flasher</h2><p>Flash Honda and Acura EPS firmware from an .rwd image</p></div></header>
    <GxNotice v-if="mode !== 'local'" tone="info">Connect to your device to use the EPS flasher.</GxNotice>
    <template v-else>
      <GxNotice tone="warn">Flashing EPS firmware can leave the car without power steering until the EPS is flashed again. You are responsible for your EPS and your vehicle. Keep a known-good stock .rwd on hand as the recovery image.</GxNotice>
      <GxNotice v-if="state.error" tone="danger">{{ state.error }}</GxNotice>
      <GxNotice v-if="state.notice" :tone="state.noticeTone">{{ state.notice }}</GxNotice>
      <p v-if="!data && !state.error" class="gx-note">Loading…</p>
      <GxNotice v-if="data && !data.visible && !active" tone="info">The EPS flasher is for Honda and Acura. This car isn't one.</GxNotice>
      <GxNotice v-if="data && !data.local" tone="warn">You can watch a flash from here, but starting one or pressing its buttons needs a local connection: be at the car, on the device's network.</GxNotice>

      <section v-if="data && active" class="gx-card gx-panel gx-stack" aria-label="Flash progress">
        <ol class="gx-eps-phases"><li v-for="(phase, index) in phases" :key="phase.label" :class="phaseClass(index)">{{ phase.label }}</li></ol>
        <dl class="gx-details">
          <dt>Image</dt><dd class="gx-eps-name">{{ worker?.image_name }}</dd>
          <dt>Bus</dt><dd>{{ worker?.bus ?? 'Not chosen yet' }}</dd>
          <dt>Dry run</dt><dd>{{ dryRunLabel }}</dd>
          <template v-if="worker?.diag"><dt>EPS check</dt><dd :class="worker.diag.ok ? 'gx-eps-ok' : 'gx-eps-bad'">{{ worker.diag.ok ? 'Passed' : 'Failed' }}<template v-if="worker.diag.software_id"> · {{ worker.diag.software_id }}</template></dd></template>
        </dl>
        <GxNotice v-if="phase === 'flashing'" tone="danger" title="Flashing">Don't turn the car off or unplug the comma.</GxNotice>
        <p class="gx-eps-message">{{ worker?.message }}</p>
        <GxNotice v-if="worker?.error && !runs.length" tone="danger">{{ worker.error }}</GxNotice>
        <p v-if="['await_confirm', 'flash_failed'].includes(phase)" class="gx-eps-confirm">Pressing <strong>FLASH</strong> erases the EPS and writes the new firmware.</p>
        <div class="gx-actions">
          <template v-if="phase === 'await_accessory'"><button class="gx-btn" :disabled="state.busy || !allowed('accessory_ready')" @click="send('accessory_ready')">Car is in accessory mode</button></template>
          <template v-else-if="phase === 'choose_bus'"><button v-for="bus in busChoices()" :key="bus" class="gx-btn" :class="{ 'gx-btn--tonal': bus !== 1 }" :disabled="state.busy || !allowed('set_bus')" @click="send('set_bus', { bus: Number(bus) })">Use bus {{ bus }}</button></template>
          <template v-else-if="phase === 'await_dry_run'">
            <button class="gx-btn" :disabled="state.busy || !allowed('dry_run')" @click="send('dry_run')">Run dry run (recommended)</button>
            <button class="gx-btn gx-btn--tonal" :disabled="state.busy || !allowed('skip_dry_run')" @click="send('skip_dry_run')">Skip dry run</button></template>
          <template v-else-if="phase === 'seed_locked'"><button class="gx-btn" :disabled="state.busy || !allowed('keep_waiting')" @click="send('keep_waiting')">Keep waiting 5 more minutes</button></template>
          <template v-else-if="phase === 'await_confirm'">
            <button class="gx-btn gx-btn--tonal gx-eps-flash" :disabled="state.busy || !data.local || !allowed('flash')" @click="sendFlash('flash')">FLASH</button>
            <button class="gx-btn gx-btn--tonal" :disabled="state.busy || !allowed('dry_run')" @click="send('dry_run')">Run dry run again</button></template>
          <template v-else-if="phase === 'flash_ok'">
            <button class="gx-btn" :disabled="state.busy || !allowed('finish')" @click="send('finish')">Finish</button>
            <button class="gx-btn gx-btn--tonal" :disabled="state.busy || !allowed('diag')" @click="send('diag')">Run EPS check (eps-diag)</button></template>
          <template v-else-if="phase === 'flash_failed'">
            <button class="gx-btn gx-btn--tonal gx-eps-flash" :disabled="state.busy || !data.local || !allowed('retry')" @click="sendFlash('retry')">FLASH again</button>
            <button class="gx-btn gx-btn--tonal" :disabled="state.busy || !allowed('diag')" @click="send('diag')">Run EPS check (eps-diag)</button>
            <button class="gx-btn gx-btn--tonal" :disabled="state.busy || !allowed('finish')" @click="send('finish')">Finish</button></template>
          <template v-else-if="phase === 'error'">
            <button class="gx-btn" :disabled="state.busy || !allowed('dry_run')" @click="send('dry_run')">Try dry run again</button>
            <button class="gx-btn gx-btn--tonal" :disabled="state.busy || !allowed('finish')" @click="send('finish')">Finish</button></template>
          <p v-else class="gx-note gx-eps-working"><span class="gx-spinner" aria-hidden="true"></span>Working…</p>
          <button v-if="allowed('abort')" class="gx-btn gx-btn--tonal" :disabled="state.busy" @click="send('abort')">{{ ['dry_run', 'seed_locked'].includes(phase) ? 'Stop' : 'Cancel' }}</button>
        </div>
      </section>

      <section v-if="data && !active && showRun" class="gx-card gx-panel gx-stack" aria-label="Last run">
        <div class="gx-step__head"><div><h3>Last run</h3><p class="gx-eps-name">{{ worker.image_name }}</p></div>
          <button class="gx-btn gx-btn--tonal" @click="state.dismissed = true">Dismiss</button></div>
        <p class="gx-eps-message">{{ worker.message }}</p>
        <GxNotice v-if="worker.error" tone="danger">{{ worker.error }}</GxNotice>
      </section>

      <section v-if="data && showRun && latestRun" class="gx-card gx-panel gx-stack" aria-label="Checklist">
        <div class="gx-eps-run" :class="'gx-eps-run--' + resultTone(latestRun)">
          <div class="gx-eps-run__head"><strong>{{ runTitle(latestRun) }}</strong>
            <span class="gx-eps-pill" :class="'gx-eps-pill--' + resultTone(latestRun)">{{ resultLabel(latestRun) }}</span>
            <span class="gx-eps-time">{{ formatSeconds(latestRun.duration) }}</span></div>
          <p v-if="latestRun.summary" class="gx-eps-run__summary">{{ latestRun.summary }}</p>
          <p v-if="latestRun.note" class="gx-note">{{ latestRun.note }}</p>
          <ol class="gx-eps-checklist" aria-live="polite">
            <li v-for="step in latestRun.steps" :key="step.key" class="gx-eps-step" :class="['gx-eps-step--' + step.state, { 'gx-eps-step--unreached': unreached(step, latestRun) }]">
              <span class="gx-eps-step__icon" aria-hidden="true"><span v-if="['active', 'waiting'].includes(step.state)" class="gx-spinner" :class="{ 'gx-eps-spinner--warn': step.state === 'waiting' }"></span><i v-else class="bi" :class="stepIcon(step)"></i></span>
              <div class="gx-eps-step__body">
                <div class="gx-eps-step__label"><span>{{ step.label }}</span><span class="gx-eps-time">{{ ['done', 'failed'].includes(step.state) ? formatSeconds(step.duration) : '' }}</span></div>
                <div v-if="stepDetail(step)" class="gx-eps-step__detail">{{ stepDetail(step) }}</div>
                <div v-if="step.state === 'active' && step.progress?.total" class="gx-progress"><div class="gx-progress__fill" :style="{ width: stepPercent(step) + '%' }"></div></div>
              </div>
            </li>
          </ol>
        </div>
        <div v-if="earlierRuns.length" class="gx-eps-history"><span class="gx-note">Earlier</span>
          <div v-for="(run, index) in earlierRuns" :key="index" class="gx-eps-history__row"><strong>{{ runTitle(run) }}</strong>
            <span class="gx-eps-pill" :class="'gx-eps-pill--' + resultTone(run)">{{ resultLabel(run) }}</span>
            <span class="gx-eps-history__summary">{{ run.summary }}</span><span class="gx-eps-time">{{ formatSeconds(run.duration) }}</span></div>
        </div>
      </section>

      <details v-if="data && showRun" class="gx-card gx-panel gx-eps-log" :open="state.showLog" @toggle="state.showLog = $event.target.open">
        <summary>Technical details</summary><pre ref="log">{{ logText }}</pre></details>

      <template v-if="data && !active && data.visible">
        <section class="gx-card gx-panel gx-stack" aria-label="Firmware images">
          <div class="gx-section__header"><i class="bi bi-cpu" aria-hidden="true"></i><span class="gx-section__title">Firmware</span></div>
          <dl class="gx-details"><dt>Your EPS</dt><dd class="gx-eps-name">{{ data.carFw || 'Unknown (the car hasn’t been fingerprinted yet)' }}</dd>
            <dt>Car</dt><dd>{{ data.parked ? 'Parked' : 'Driving: park and turn the car off to flash' }}</dd></dl>
          <div class="gx-actions">
            <label class="gx-btn gx-btn--tonal gx-eps-upload" :aria-disabled="state.uploading || !data.local">{{ state.uploading ? 'Uploading…' : 'Upload .rwd' }}
              <input type="file" accept=".rwd" :disabled="state.uploading || !data.local" @change="upload"></label>
            <label v-if="matching.length && matching.length < images.length" class="gx-eps-check"><input type="checkbox" v-model="state.showAll"> Show all {{ images.length }} images</label>
          </div>
          <p v-if="!images.length" class="gx-note">No .rwd images yet. Upload one (saved to {{ data.uploadFolder }}, kept across updates), or copy it to {{ data.rwdFolder }} (cleared by updates).</p>
          <p v-else-if="!matching.length && data.carFw" class="gx-note gx-note--warning">No image here lists your EPS software. All images are shown.</p>
          <div class="gx-eps-images" role="radiogroup" aria-label="Firmware image">
            <label v-for="image in visibleImages" :key="image.id" class="gx-eps-image" :class="{ 'gx-eps-image--selected': state.selected === image.id }">
              <input type="radio" name="gx-eps-image" :checked="state.selected === image.id" @change="select(image)">
              <div class="gx-eps-image__body"><div class="gx-eps-name">{{ image.name }}</div>
                <div class="gx-eps-badges">
                  <span v-if="image.matches" class="gx-eps-pill gx-eps-pill--ok">Matches your EPS</span>
                  <span v-else class="gx-eps-pill gx-eps-pill--warn">Not listed for your EPS</span>
                  <span v-if="image.flashable" class="gx-eps-pill gx-eps-pill--ok">Checksums OK</span>
                  <span v-else class="gx-eps-pill gx-eps-pill--failed">Can't be flashed</span>
                  <span class="gx-eps-pill">{{ {saved: 'saved', rwd: 'rwd/'}[image.source] || 'eps_tools/' }}</span>
                  <span class="gx-eps-pill">{{ formatBytes(image.size) }}</span>
                </div>
                <p v-if="image.problem" class="gx-note gx-note--danger">{{ image.problem }}</p>
              </div>
            </label>
          </div>
        </section>

        <section v-if="selectedImage" class="gx-card gx-panel gx-stack" aria-label="Start">
          <div class="gx-section__header"><i class="bi bi-play-circle" aria-hidden="true"></i><span class="gx-section__title">Start</span></div>
          <p>Only the panda connection stops while the flasher runs. openpilot, the device screen and this page keep running. You'll switch the car to accessory mode in the next step.</p>
          <label class="gx-eps-check"><input type="checkbox" v-model="state.carOff"> The car is fully off (ignition off)</label>
          <label v-if="!selectedImage.matches" class="gx-eps-check gx-eps-check--danger"><input type="checkbox" v-model="state.acceptMismatch"> This image doesn't list {{ data.carFw || 'your EPS' }}. Flash it anyway.</label>
          <div class="gx-actions"><button class="gx-btn" :disabled="!canStart" @click="start()">{{ state.busy ? 'Starting…' : 'Start flasher' }}</button>
            <span class="gx-note gx-eps-name">{{ selectedImage.name }}</span></div>
        </section>
      </template>
    </template>
  </div>`,
}
