import assert from "node:assert/strict"
import { GalaxySettingRow, rowProgress } from "../web/js/galaxy-setting-row.js"
import { SettingsFeed } from "../web/js/settings.js"
import { createRenderer, nextTick } from "../web/vendor/vue/vue.esm-browser.js"

const flush = async () => { for (let i = 0; i < 10; i++) await Promise.resolve() }
const response = body => ({ ok: true, status: 200, json: async () => body, clone() { return response(body) } })

// ---- rowProgress -------------------------------------------------------------------------------------------------
assert.deepEqual(rowProgress({ progress: { step: 3, steps: 8, label: "Saving backup" } }),
  { step: 3, steps: 8, label: "Saving backup", text: "Step 3 of 8 · Saving backup" })
assert.equal(rowProgress({ progress: { step: 3, steps: 8 } }).text, "Step 3 of 8")
for (const bad of [undefined, null, {}, { step: 0, steps: 8 }, { step: 9, steps: 8 }, { step: 1.5, steps: 8 }, { step: "x", steps: 8 }])
  assert.equal(rowProgress({ progress: bad }), null)
assert.equal(rowProgress({}), null)

// ---- the real row template ---------------------------------------------------------------------------------------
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
function render(row) {
  const host = node("host")
  const app = renderer.createApp(GalaxySettingRow, { row, index: 0, saveValue: async () => {} })
  app.config.compilerOptions.decodeEntities = raw => raw
  app.mount(host)
  return { host, app }
}
const base = { id: "xcp_auto_setup", label: "Set up XCP automatically", value: "Running 3/8", reason: "Saving backup…", available: false, action: false, confirm: true }

{
  const { host, app } = render({ ...base, progress: { step: 3, steps: 8, label: "Saving backup" } })
  await nextTick()
  const bar = all(host).find(item => item.props.role === "progressbar")
  assert.ok(bar, "a progress bar is rendered")
  assert.equal(bar.props["aria-valuenow"], 3)
  assert.equal(bar.props["aria-valuemax"], 8)
  assert.equal(Number(bar.props["aria-valuemin"]), 0)
  assert.equal(bar.props["aria-valuetext"], "Step 3 of 8 · Saving backup")
  assert.equal(bar.children[0].props.style.width, "37.5%")
  assert.match(text(host), /Step 3 of 8 · Saving backup/)
  app.unmount()
}
{
  const { host, app } = render({ ...base, value: "Ok", progress: undefined })
  await nextTick()
  assert.equal(all(host).find(item => item.props.role === "progressbar"), undefined, "no bar once the run has finished")
  app.unmount()
}

// ---- SettingsFeed polls every second while a run is live -----------------------------------------------------------
// Outside a run it keeps the page's normal refresh (5000 ms for the vehicle page since StarPilot 7.1.3).
function feedFixture() {
  const delays = []
  const requests = []
  const feed = new SettingsFeed({ publish: () => {}, later: (fn, ms) => { delays.push(ms); return delays.length }, cancelTimer: () => {},
    fetcher: (url, options) => new Promise(resolve => requests.push({ url, options, resolve })) })
  return { feed, delays, reply: async (index, body) => { requests[index].resolve(response(body)); await flush() } }
}
const page = rows => ({ page: "vehicle", title: "Vehicle", view: "v", settingsMode: "advanced", rows })
const row = extra => ({ label: "Set up XCP automatically", value: "Ready", available: true, action: true, ...extra })
const pollDelay = async rows => {
  const { feed, delays, reply } = feedFixture()
  feed.start("vehicle")
  await reply(0, page(rows))
  const delay = delays.at(-1)
  feed.stop()
  return delay
}
assert.equal(await pollDelay([row({})]), 5000, "idle page keeps the normal poll")
assert.equal(await pollDelay([row({ value: "Running", available: false })]), 1000)
assert.equal(await pollDelay([row({ value: "Running 3/8", progress: { step: 3, steps: 8, label: "Saving backup" } })]), 1000)
assert.equal(await pollDelay([row({ value: "Done" })]), 5000, "back to normal when the run is done")
assert.equal(await pollDelay([row({ value: "Interrupted", headline: "Interrupted (the device restarted?)", headlineStatus: "failed" })]), 5000, "a stale run does not keep the fast poll")
{
  const { feed, delays, reply } = feedFixture()
  feed.start("vehicle")
  await reply(0, page([row({ value: "Running 3/8", progress: { step: 3, steps: 8, label: "Saving backup" } })]))
  assert.equal(delays.at(-1), 1000)
  feed.pollTimer = null // fire the poll: it reloads quietly and reschedules from the new data
  feed.load("vehicle")
  await reply(1, page([row({ value: "Ok" })]))
  assert.equal(delays.at(-1), 5000)
  feed.stop()
}
console.log("XCP progress row and fast poll verified")
