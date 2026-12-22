import assert from "node:assert/strict"
import { GalaxySettingRow, rowLog, rowHeadline, atBottom } from "../web/js/galaxy-setting-row.js"
import { SettingsFeed } from "../web/js/settings.js"
import { createRenderer, nextTick, reactive, h } from "../web/vendor/vue/vue.esm-browser.js"

// ---- pure helpers ------------------------------------------------------------------------------------------------
assert.deepEqual(rowLog({ log: ["a", "b"] }), ["a", "b"])
assert.deepEqual(rowLog({ log: ["a", 3, null, "b"] }), ["a", "b"], "non-strings are dropped")
assert.deepEqual(rowLog({}), [])
assert.deepEqual(rowLog({ log: "nope" }), [])
assert.equal(rowLog({ log: Array.from({ length: 300 }, (_, i) => `l${i}`) }).length, 200)
assert.equal(rowLog({ log: Array.from({ length: 300 }, (_, i) => `l${i}`) }).at(-1), "l299", "keeps the newest")

assert.deepEqual(rowHeadline({ headline: "FW x supported", headlineStatus: "ok" }), { text: "FW x supported", tone: "ok" })
for (const tone of ["warning", "failed", "timeout", "refused"]) assert.equal(rowHeadline({ headline: "x", headlineStatus: tone }).tone, tone)
assert.equal(rowHeadline({ headline: "x", headlineStatus: "weird" }).tone, "info")
assert.equal(rowHeadline({ headline: "" }), null)
assert.equal(rowHeadline({}), null)
assert.equal(rowHeadline({ headline: "x", progress: { step: 2, steps: 8, label: "y" } }), null, "no headline while a run is live")

// stick-to-bottom rule
assert.equal(atBottom({ scrollTop: 300, clientHeight: 200, scrollHeight: 500 }), true, "exactly at the bottom")
assert.equal(atBottom({ scrollTop: 290, clientHeight: 200, scrollHeight: 500 }), true, "within the slack")
assert.equal(atBottom({ scrollTop: 100, clientHeight: 200, scrollHeight: 500 }), false, "scrolled up to read")
assert.equal(atBottom({ scrollTop: 0, clientHeight: 200, scrollHeight: 200 }), true, "nothing to scroll")
assert.equal(atBottom(undefined), true)

// ---- the real row template -----------------------------------------------------------------------------------------
const node = (type, text = "") => ({ type, text, props: {}, children: [], parent: null })
const renderer = createRenderer({
  createElement: type => node(type), createText: text => node("text", text), createComment: text => node("comment", text),
  setText: (item, text) => { item.text = text }, setElementText: (item, text) => { item.text = text },
  patchProp: (item, key, before, after) => { item.props[key] = after },
  insert: (item, parent, anchor = null) => { item.parent = parent; const i = parent.children.indexOf(anchor); parent.children.splice(i < 0 ? parent.children.length : i, 0, item) },
  remove: item => { const i = item.parent?.children.indexOf(item); if (i >= 0) item.parent.children.splice(i, 1) },
  parentNode: item => item.parent, nextSibling: () => null,
})
const all = item => [item, ...item.children.flatMap(all)]
const text = item => item.text + item.children.map(text).join("")
function mount(initial) {
  const state = reactive({ row: initial })
  const host = node("host")
  const app = renderer.createApp({ render: () => h(GalaxySettingRow, { row: state.row, index: 0, saveValue: async () => {} }) })
  app.config.compilerOptions.decodeEntities = raw => raw
  app.mount(host)
  return { host, app, state }
}
const base = { id: "xcp_auto_setup", label: "Set up XCP automatically", value: "Running 3/8", reason: "Saving backup…", available: false, action: false, confirm: true }
const logOf = host => all(host).find(item => item.props.role === "log")

{ // running: bar, then the terminal box with the lines
  const { host, app } = mount({ ...base, progress: { step: 3, steps: 8, label: "Saving backup" }, log: ["── Step 3/8 · Saving backup ──", "Saved FD07 backup: /data/x.json", "<b>not html</b>"] })
  await nextTick()
  const box = logOf(host)
  assert.ok(box, "terminal box rendered")
  assert.equal(box.type, "pre")
  assert.equal(box.props["aria-live"], "off", "the log box is not announced line by line")
  assert.equal(box.props.class, "gx-terminal")
  assert.equal(box.props.tabindex, "0")
  assert.equal(text(box), "── Step 3/8 · Saving backup ──\nSaved FD07 backup: /data/x.json\n<b>not html</b>", "lines joined by newlines, text only")
  const items = all(host)
  assert.ok(items.indexOf(items.find(i => i.props.role === "progressbar")) < items.indexOf(box), "the box sits under the bar")
  assert.equal(items.find(i => i.props.class?.includes?.("gx-row__headline")), undefined, "no headline while running")
  app.unmount()
}
for (const [status, tone] of [["ok", "ok"], ["warning", "warning"], ["failed", "failed"], ["timeout", "timeout"], ["refused", "refused"]]) { // finished: headline + kept log
  const { host, app } = mount({ ...base, value: "Failed", available: true, action: true, headline: "ERROR: radar said no", headlineStatus: status, log: ["a", "ERROR: radar said no"] })
  await nextTick()
  const line = all(host).find(item => item.props.class?.includes?.("gx-row__headline"))
  assert.ok(line, "headline rendered")
  assert.equal(line.props.class, `gx-row__headline gx-row__headline--${tone}`)
  assert.equal(text(line), "ERROR: radar said no")
  assert.equal(all(host).find(item => item.props.role === "progressbar"), undefined)
  assert.equal(text(logOf(host)), "a\nERROR: radar said no", "the last run's output stays visible")
  app.unmount()
}
{ // a row with neither shows neither
  const { host, app } = mount({ ...base, value: "Ready", available: true, action: true })
  await nextTick()
  assert.equal(logOf(host), undefined)
  assert.equal(all(host).find(item => item.props.class?.includes?.("gx-row__headline")), undefined)
  app.unmount()
}

{ // stick-to-bottom across re-renders (one per poll)
  const { host, app, state } = mount({ ...base, log: ["1", "2"] })
  await nextTick()
  const box = logOf(host)
  const geometry = (scrollHeight, clientHeight = 200) => { box.scrollHeight = scrollHeight; box.clientHeight = clientHeight }
  geometry(500)
  state.row = { ...base, log: ["1", "2", "3"] }; await nextTick()
  assert.equal(logOf(host), box, "the same <pre> is patched, not replaced, so the browser keeps its scroll position")
  assert.equal(box.scrollTop, 500, "following by default: jumps to the newest line")
  box.scrollTop = 100 // the reader scrolls up
  box.props.onScroll()
  geometry(600)
  state.row = { ...base, log: ["1", "2", "3", "4"] }; await nextTick()
  assert.equal(box.scrollTop, 100, "reader scrolled up: re-render leaves the position alone")
  box.scrollTop = 400 // back to the bottom
  box.props.onScroll()
  geometry(700)
  state.row = { ...base, log: ["1", "2", "3", "4", "5"] }; await nextTick()
  assert.equal(box.scrollTop, 700, "back at the bottom: follows again")
  app.unmount()
}

{ // a new run (empty log, or the old last line is gone) follows the newest line again, even after the reader scrolled up
  const { host, app, state } = mount({ ...base, log: ["1", "2", "3"] })
  await nextTick()
  const box = logOf(host)
  box.scrollHeight = 500; box.clientHeight = 200
  box.scrollTop = 100; box.props.onScroll() // reader scrolled up
  state.row = { ...base, log: ["1", "2", "3", "4"] }; await nextTick()
  assert.equal(box.scrollTop, 100, "same run: still reading")
  state.row = { ...base, log: ["2", "3", "4", "5"] }; await nextTick() // rolling tail dropped line 1: same run
  assert.equal(box.scrollTop, 100, "rolling window of the same run keeps the reader's position")
  state.row = { ...base, log: ["── Step 1/8 · Checking car is parked ──"] }; await nextTick()
  assert.equal(logOf(host).scrollTop, 500, "new run: follows again")
  const second = logOf(host)
  second.scrollHeight = 900; second.clientHeight = 200; second.scrollTop = 0; second.props.onScroll()
  state.row = { ...base, log: [] }; await nextTick()
  assert.equal(logOf(host), undefined, "empty log: no box")
  state.row = { ...base, log: ["fresh"] }; await nextTick()
  const third = logOf(host); third.scrollHeight = 300; third.clientHeight = 100
  state.row = { ...base, log: ["fresh", "more"] }; await nextTick()
  assert.equal(third.scrollTop, 300, "follows after an empty log")
  app.unmount()
}

{ // a running row shows the bar and the right-side value only: no description and no duplicate value line under the title
  const running = { ...base, value: "Running 3/8", reason: "Saving backup…", progress: { step: 3, steps: 8, label: "Saving backup" } }
  const { host, app } = mount(running)
  await nextTick()
  const descs = all(host).filter(item => item.props.class === "gx-row__desc")
  assert.deepEqual(descs.map(text), [], "no description / value line while a step is running")
  assert.equal(text(host).split("Saving backup").length - 1, 1, "the label appears once (in the bar text)")
  assert.match(text(host), /Running 3\/8/, "the right-side value stays")
  assert.equal(all(host).find(item => item.props.class?.includes?.("gx-progress__text")).props["aria-live"], "polite")
  app.unmount()
  const idle = mount({ ...base, value: "Failed", reason: "Unlocks XCP.", available: true, action: true, headline: "x", headlineStatus: "failed" })
  await nextTick()
  assert.deepEqual(all(idle.host).filter(item => item.props.class === "gx-row__desc").map(text), [" Unlocks XCP.", "Failed"], "an idle row keeps both")
  idle.app.unmount()
}

{ // CSS: long lines wrap inside the box, and the warning tone has a color
  const { readFileSync } = await import("node:fs")
  const css = readFileSync(new URL("../web/css/galaxy.css", import.meta.url), "utf8")
  const terminal = css.match(/\.gx-terminal \{[^}]*\}/s)[0]
  assert.match(terminal, /white-space: pre-wrap/)
  assert.match(terminal, /overflow-wrap: anywhere/)
  assert.match(css, /\.gx-row__headline--warning \{ color: var\(--warning\)/)
}

// ---- the log rides the same settings data: the poll stays at 1000 ms while the row shows a run --------------------------
{
  const delays = []
  const requests = []
  const feed = new SettingsFeed({ publish: () => {}, later: (fn, ms) => { delays.push(ms); return delays.length }, cancelTimer: () => {},
    fetcher: (url, options) => new Promise(resolve => requests.push({ url, options, resolve })) })
  feed.start("vehicle")
  const body = { page: "vehicle", title: "Vehicle", view: "v", settingsMode: "advanced",
    rows: [{ label: "Set up", value: "Running 3/8", available: false, action: false, progress: { step: 3, steps: 8, label: "x" }, log: ["a"] }] }
  const reply = { ok: true, status: 200, json: async () => body, clone() { return reply } }
  requests[0].resolve(reply)
  for (let i = 0; i < 10; i++) await Promise.resolve()
  assert.equal(delays.at(-1), 1000)
  feed.stop()
}
console.log("XCP log box, headline and stick-to-bottom verified")
