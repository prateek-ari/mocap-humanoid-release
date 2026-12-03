import { describe, expect, it } from 'vitest'
import { k1Banner } from './SetupView'
import type { K1LiveRun } from './setupApi'

function run(over: Partial<K1LiveRun>): K1LiveRun {
  return {
    action: 'check', running: false, started_at: 1, finished_at: 2,
    settings: { net: '192.168.10.10', operator: 'op', head: true, time_limit_s: 600 },
    checks: [], live: null, result: null, stop_requested: false, robot_data: null,
    session: null, lines: [], log: '', ...over,
  }
}

describe('k1Banner reconnect (2026-12-03: robot software not on the cable)', () => {
  it('a check with no answer points to Reconnect robot', () => {
    const banner = k1Banner(run({ result: { outcome: 'refused', reason: "REFUSED: auto-check 1 (robot) failed: the robot's software did not answer on the robot cable. Check: ..." } }))
    expect(banner.tone).toBe('bad')
    expect(banner.detail).toContain('Press Reconnect robot')
  })
  it('shows reconnecting, reconnected and not reconnected', () => {
    expect(k1Banner(run({ action: 'reconnect', running: true, finished_at: null })).title).toBe('Reconnecting the robot…')
    const ok = k1Banner(run({ action: 'reconnect', result: { outcome: 'passed', reason: null } }))
    expect(ok.tone).toBe('ok')
    expect(ok.detail).toContain('Check robot')
    const bad = k1Banner(run({ action: 'reconnect', result: { outcome: 'refused', reason: 'REFUSED: this laptop cannot log in to the robot' } }))
    expect(bad).toMatchObject({ tone: 'bad', title: 'Robot not reconnected', detail: 'this laptop cannot log in to the robot' })
  })
})
