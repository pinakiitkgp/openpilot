import assert from 'node:assert/strict'
import { compile } from '../web/vendor/vue/vue.esm-browser.js'
import { EpsFlashPage, formatBytes, formatSeconds } from '../web/js/eps-flash.js'

// The template compiles without errors.
const errors = []
compile(EpsFlashPage.template, { decodeEntities: value => value.replaceAll('&amp;', '&'), onError: error => errors.push(error.message) })
assert.deepEqual(errors, [])

assert.equal(formatSeconds(null), '')
assert.equal(formatSeconds(0.4), '')
assert.equal(formatSeconds(42.4), '42s')
assert.equal(formatSeconds(125), '2m 5s')
assert.equal(formatBytes(0), '0 KB')
assert.equal(formatBytes(327680), '320 KB')
assert.equal(formatBytes(4 * 1024 * 1024), '4.00 MB')

// Computed values evaluated against a plain instance (getters stand in for Vue's computed cache).
function instance(data, state = {}) {
  const ctx = { state: { selected: '', showAll: false, carOff: false, acceptMismatch: false, busy: false, dismissed: false, ...state } }
  ctx.state.data = data
  for (const [name, fn] of Object.entries(EpsFlashPage.computed)) Object.defineProperty(ctx, name, { get: () => fn.call(ctx) })
  return ctx
}
const good = { id: '/u/good.rwd', name: 'good.rwd', flashable: true, matches: true }
const other = { id: '/u/other.rwd', name: 'other.rwd', flashable: true, matches: false }
const broken = { id: '/u/bad.rwd', name: 'bad.rwd', flashable: false, matches: true, problem: 'firmware checksum failed' }
const page = { version: 1, local: true, parked: true, images: [good, other, broken], worker: { active: false, status: null } }

let view = instance(page, { selected: good.id })
assert.equal(view.canStart, false, 'needs the car-off confirmation')
view.state.carOff = true
assert.equal(view.canStart, true)
view.state.busy = true
assert.equal(view.canStart, false)
view.state.busy = false

view = instance({ ...page, local: false }, { selected: good.id, carOff: true })
assert.equal(view.canStart, false, 'remote connections can only watch')
view = instance({ ...page, parked: false }, { selected: good.id, carOff: true })
assert.equal(view.canStart, false, 'never while driving')
view = instance(page, { selected: broken.id, carOff: true })
assert.equal(view.canStart, false, 'an image eps-update.py refuses never starts')
view = instance(page, { selected: other.id, carOff: true })
assert.equal(view.canStart, false, 'an image that does not list this EPS needs the extra confirmation')
view.state.acceptMismatch = true
assert.equal(view.canStart, true)

// Matching images are listed first; everything is shown when none match.
assert.deepEqual(instance(page).visibleImages.map(image => image.name), ['good.rwd', 'bad.rwd'])
assert.equal(instance(page, { showAll: true }).visibleImages.length, 3)
assert.equal(instance({ ...page, images: [other] }).visibleImages.length, 1)

// The FLASH button sends the worker's confirm word itself: nothing to type.
{
  const sent = []
  const view = instance(page)
  view.send = (action, args) => sent.push([action, args])
  EpsFlashPage.methods.sendFlash.call(view, 'flash'); EpsFlashPage.methods.sendFlash.call(view, 'retry')
  assert.deepEqual(sent, [['flash', { confirm: 'FLASH' }], ['retry', { confirm: 'FLASH' }]])
  assert.match(EpsFlashPage.template, /gx-eps-flash[^>]*>FLASH</)
  assert.doesNotMatch(EpsFlashPage.template, /Type <strong>FLASH/)
}

// Run history: latest run gets the checklist, earlier runs are newest first, and the phase stepper follows the worker.
const runs = [{ kind: 'dry_run', attempt: 1, result: 'ok', steps: [] }, { kind: 'dry_run', attempt: 2, result: 'ok', steps: [] },
  { kind: 'flash', attempt: 1, result: 'running', steps: [] }]
view = instance({ ...page, worker: { active: true, status: { state: 'flashing', runs, allowed: [] } } })
assert.equal(view.active, true)
assert.equal(view.latestRun.kind, 'flash')
assert.deepEqual(view.earlierRuns.map(run => run.attempt), [2, 1])
assert.equal(view.phases[view.phaseIndex].label, 'Flash')
assert.equal(EpsFlashPage.methods.runTitle(runs[1]), 'Dry run #2')
assert.equal(EpsFlashPage.methods.resultLabel({ kind: 'flash', result: 'ok' }), 'Flashed')
assert.equal(EpsFlashPage.methods.resultLabel({ kind: 'dry_run', result: 'locked' }), 'Waiting on EPS')

// A finished run stays on screen until dismissed.
view = instance({ ...page, worker: { active: false, status: { state: 'finished', runs } } })
assert.equal(view.showRun, true)
view.state.dismissed = true
assert.equal(view.showRun, false)
