import { useEffect, useMemo, useRef, useState } from 'react'
import { apiClient, request, toApiError } from '../../api/client'
import { FleetMap } from '../../components/robots/FleetMap'
import { robotDisplayName, useDestinations } from '../../hooks/useDestinations'

type Task = { task_id: string; request_id: string; request_ids?: string[]; mode: string; destination_id: string;
  robot_id: string | null; requested_robot_id?: string | null; assignment_mode?: 'auto' | 'manual';
  status: string; submission: string; mission_phase: string | null; cancel_requested?: boolean; detail?: string;
  recovery_state?: string; recovery_history?: { event: string; reason?: string; target?: string; robot_id?: string }[];
  manual_intervention?: { robot_id?: string; mission_phase?: string; position?: number[] | null;
    loaded?: boolean; reason?: string; recovery_history?: unknown[] } | null;
  signals?: { action: string; submission: string; reply: { error?: string } | null }[] }
type Pose = { x: number; y: number; yaw: number }
type Robot = { robot_id: string; state?: string; mission_phase: string; telemetry: string;
  request_id: string | null; task_id?: string | null; destination_id?: string | null;
  online?: boolean; pose?: Pose }
type Safety = { state?: string; output_v?: number; output_w?: number; sensor_fresh?: boolean;
  detector_fresh?: boolean; dynamic_fresh?: boolean; fleet_fresh?: boolean }
type Dynamic = { stage?: string; camera_fresh?: boolean; lidar_fresh?: boolean; sensor_fresh?: boolean }
type View = { ready: boolean; error: string | null; site_id: string; tasks: Task[]; robots: Robot[];
  controls?: { key: string; submission: string; reply: { error?: string } | null }[];
  fleet: { destinations?: string[]; supervisors?: Record<string, { confirmation_pose_valid?: boolean }>;
    safety?: Record<string, Safety>; dynamic?: Record<string, Dynamic>;
    navigation_events?: Record<string, Record<string, unknown>> } }
type Mode = 'KITCHEN_PICKUP' | 'DELIVER_DIRECT' | 'TABLE_COLLECT'
type AssignmentMode = 'auto' | 'manual'
type Draft = { type: 'SERVE'; mode: Mode; destination_id: string; client_request_id: string; assignment_mode?: AssignmentMode; robot_id?: string }
const draftKey = 'personal-order-draft-v1'
const terminal = ['SUCCEEDED', 'FAILED', 'CANCELED']
const labels: Record<Mode, string> = {
  KITCHEN_PICKUP: '주방에서 적재 후 서빙',
  DELIVER_DIRECT: '선택 테이블 호출',
  TABLE_COLLECT: '선택 테이블에서 회수',
}
const randomSafeModes: Mode[] = ['DELIVER_DIRECT', 'TABLE_COLLECT']
const robotIds = ['robot_01', 'robot_02']

function readDraft(): Draft | null {
  try { return JSON.parse(sessionStorage.getItem(draftKey) ?? 'null') as Draft | null } catch { return null }
}
function tableNumber(id: string): number {
  const match = id.match(/(\d+)$/)
  return match ? Number(match[1]) : Number.MAX_SAFE_INTEGER
}
function displayValue(value: unknown): string {
  if (value === true) return '정상'
  if (value === false) return '오류/미수신'
  if (value === null || value === undefined || value === '') return '미제공'
  return String(value)
}

export function PersonalFleetConsole() {
  const [view, setView] = useState<View | null>(null)
  const [error, setError] = useState('')
  const [message, setMessage] = useState('')
  const [table, setTable] = useState('')
  const [selectedRobot, setSelectedRobot] = useState(robotIds[0])
  const [assignmentMode, setAssignmentMode] = useState<AssignmentMode>('auto')
  const [draft, setDraft] = useState<Draft | null>(readDraft)
  const busy = useRef(false)
  const polling = useRef(false)
  const [pending, setPending] = useState(false)
  const [online, setOnline] = useState(false)
  const { destinations, labelOf, error: semanticsError } = useDestinations()
  const tables = useMemo(() => destinations.slice().sort((a, b) => tableNumber(a.id) - tableNumber(b.id) || a.id.localeCompare(b.id)), [destinations])
  const taskSerials = useMemo(() => {
    const serials = new Map<string, string>()
    const robotSerials: Record<string, number> = {}
    for (const task of view?.tasks ?? []) {
      if (!task.robot_id) continue
      robotSerials[task.robot_id] = (robotSerials[task.robot_id] ?? 0) + 1
      const robotNumber = task.robot_id === 'robot_01' ? 1 : task.robot_id === 'robot_02' ? 2 : task.robot_id
      const serial = `로봇${robotNumber}-${robotSerials[task.robot_id]}`
      serials.set(task.task_id, serial)
      serials.set(task.request_id, serial)
    }
    return serials
  }, [view?.tasks])
  const displayTaskSerial = (taskId: string | null | undefined) => taskId ? taskSerials.get(taskId) ?? '배정 대기' : '없음'
  const robotTasksById = useMemo(() => {
    const grouped: Record<string, Task[]> = Object.fromEntries(robotIds.map(robotId => [robotId, []]))
    for (const task of view?.tasks ?? []) {
      if (task.robot_id && !terminal.includes(task.status)) grouped[task.robot_id]?.push(task)
    }
    for (const robotId of robotIds) {
      const requestId = view?.robots.find(robot => robot.robot_id === robotId)?.request_id
      grouped[robotId].sort((a, b) => Number(b.request_id === requestId) - Number(a.request_id === requestId))
    }
    return grouped
  }, [view?.tasks, view?.robots])
  const refresh = async () => {
    const next = await request(apiClient.get<View>('/api/personal/status'))
    setView(next); setOnline(true)
  }
  useEffect(() => {
    let live = true
    const poll = async () => {
      if (polling.current || busy.current) return
      polling.current = true
      try {
        const next = await request(apiClient.get<View>('/api/personal/status'))
        if (live) { setView(next); setOnline(true) }
      } catch (e) { if (live) { setOnline(false); setError(toApiError(e).message) } }
      finally { polling.current = false }
    }
    void poll()
    const timer = setInterval(() => void poll(), 1000)
    return () => { live = false; clearInterval(timer) }
  }, [])
  useEffect(() => {
    if (!tables.length) { setTable(''); return }
    if (!tables.some(item => item.id === table)) setTable(tables[0].id)
  }, [destinations, table])
  const run = async (call: () => Promise<void>) => {
    if (busy.current) return
    busy.current = true; setPending(true); setError(''); setMessage('')
    try { await call(); await refresh() }
    catch (e) { setError(toApiError(e).message) }
    finally { busy.current = false; setPending(false) }
  }
  const submit = (mode: Mode, destinationId = table) => run(async () => {
    const body = draft ?? { type: 'SERVE' as const, mode, destination_id: destinationId,
      client_request_id: crypto.randomUUID(), assignment_mode: assignmentMode,
      ...(assignmentMode === 'manual' ? { robot_id: selectedRobot } : {}) }
    sessionStorage.setItem(draftKey, JSON.stringify(body)); setDraft(body)
    const task = await request(apiClient.post<Task>('/api/tasks', body))
    const requested = body.assignment_mode === 'manual' ? ' · 요청 ' + robotDisplayName(body.robot_id ?? selectedRobot) : ' · 자동 배정'
    setMessage(labels[body.mode] + ' 임무가 ' + task.submission + ' 상태로 접수됐습니다' + requested + '.')
    sessionStorage.removeItem(draftKey); setDraft(null)
  })
  const addRandomFive = () => run(async () => {
    if (tables.length === 0) throw new Error('저장된 지도에 서빙 가능한 테이블이 없습니다.')
    if (!window.confirm('바로 서빙·테이블 회수 임무 5개를 무작위 테이블에 추가할까요?')) return
    let accepted = 0
    for (let index = 0; index < 5; index++) {
      const destination = tables[Math.floor(Math.random() * tables.length)]
      const mode = randomSafeModes[Math.floor(Math.random() * randomSafeModes.length)]
      await request(apiClient.post<Task>('/api/tasks', {
        type: 'SERVE', mode, destination_id: destination.id, client_request_id: crypto.randomUUID(),
        assignment_mode: assignmentMode, ...(assignmentMode === 'manual' ? { robot_id: selectedRobot } : {}),
      }))
      accepted++
    }
    setMessage(`무작위 임무 ${accepted}개를 Fleet 배정 대기열에 추가했습니다.`)
  })
  const cancelAllTasks = () => run(async () => {
    const targets = (view?.tasks ?? []).filter(task => !terminal.includes(task.status) && !task.cancel_requested)
    if (!targets.length) { setMessage('취소 요청할 진행 중 임무가 없습니다.'); return }
    if (!window.confirm(`진행 중인 임무 ${targets.length}개에 모두 취소를 요청할까요? 이동 중인 로봇은 각 취소 명령을 처리한 뒤 정지합니다.`)) return
    let accepted = 0
    const failures: string[] = []
    for (const task of targets) {
      try {
        await request(apiClient.post('/api/tasks/' + task.task_id + '/cancel'))
        accepted++
      } catch (e) {
        failures.push(`${displayTaskSerial(task.task_id)}: ${toApiError(e).message}`)
      }
    }
    setMessage(`${targets.length}개 중 ${accepted}개 임무의 취소 요청을 전달했습니다. 로봇별 상태가 CANCELED로 바뀌는지 확인하세요.`)
    if (failures.length) setError(`취소 요청 실패: ${failures.join(' · ')}`)
  })
  const signal = (task: Task, action: string, source: string) => run(async () => {
    const reply = await request(apiClient.post<{ submission: string }>('/api/tasks/' + task.task_id + '/signals', { action, source }))
    setMessage(`${displayTaskSerial(task.task_id)}: 확인 전달 ${reply.submission}`)
  })
  const home = (robot: string) => run(async () => {
    const key = 'personal-home-' + robot
    const id = sessionStorage.getItem(key) ?? crypto.randomUUID()
    sessionStorage.setItem(key, id)
    const reply = await request(apiClient.post<{ submission: string }>(`/api/robots/${robot}/home`, { client_request_id: id }))
    setMessage(`${robot}: 복귀 전달 ${reply.submission}`)
    sessionStorage.removeItem(key)
  })
  const ready = online && view?.ready === true
  const showError = error || (online ? view?.error : null)

  return <div className="page">
    <div className="page-header"><div>
      <h1>테스트</h1>
      <p>로봇·사람 시뮬레이션 실행과 임무 결과를 확인합니다. 배차는 TEAM Fleet가 담당합니다.</p>
      <p role="status">{ready ? `연결됨 · ${view?.site_id}` : `조작 대기 · ${view?.error ?? (error || '연결 확인 중')}`}</p>
      {showError && <p role="alert">Backend/Fleet 연결 상태: {showError}</p>}
      {message && <p role="status">{message}</p>}
    </div></div>

    <div className="robot-layout personal-layout">
      <div className="robot-side">
        <section className="card personal-robot-simulation" style={{ padding: 16 }} aria-labelledby="robot-simulation-title">
          <div className="card-header"><h2 id="robot-simulation-title">로봇 시뮬레이션</h2></div>
          <p>시험할 로봇을 고른 뒤 테이블과 임무를 지정하세요.</p>
          <strong>시험 대상 로봇</strong>
          <div role="group" aria-label="시험 대상 로봇 선택" style={{ display: 'flex', gap: 8, margin: '8px 0 16px' }}>
            {robotIds.map(robotId => <button key={robotId} type="button" className={selectedRobot === robotId ? 'btn btn-primary' : 'btn'}
              aria-pressed={selectedRobot === robotId} onClick={() => setSelectedRobot(robotId)}>{robotDisplayName(robotId)}</button>)}
          </div>
          <strong>테이블</strong>
          <div role="group" aria-label="서빙 테이블 선택" style={{ display: 'flex', flexWrap: 'wrap', gap: 8, margin: '8px 0 16px' }}>
            {tables.map(item => <button key={item.id} type="button" className={table === item.id ? 'btn btn-primary' : 'btn'}
              aria-pressed={table === item.id} disabled={pending || !!draft} onClick={() => setTable(item.id)}>
              {tableNumber(item.id) === Number.MAX_SAFE_INTEGER ? item.label : `T${tableNumber(item.id)}`}
            </button>)}
            {!tables.length && <span role="status">{semanticsError ? `테이블 목록을 불러오지 못했습니다: ${semanticsError}` : '저장된 지도에 서빙 가능한 테이블이 없습니다.'}</span>}
          </div>
          {draft ? <div role="alert">
            <p>확인되지 않은 임무 요청이 있습니다: {labels[draft.mode]} · {draft.destination_id}. 같은 요청 ID로만 재시도할 수 있습니다.</p>
            <button type="button" className="btn" disabled={!ready || pending} onClick={() => void submit(draft.mode, draft.destination_id)}>동일 요청 재시도</button>
          </div> : <>
            <strong>임무 지정</strong>
            <strong>배정 방식</strong>
          <div role="group" aria-label="임무 배정 방식" style={{ display: 'flex', gap: 8, margin: '8px 0 12px' }}>
            <button type="button" className={assignmentMode === 'auto' ? 'btn btn-primary' : 'btn'}
              aria-pressed={assignmentMode === 'auto'} disabled={pending || !!draft}
              onClick={() => setAssignmentMode('auto')}>자동 배정</button>
            <button type="button" className={assignmentMode === 'manual' ? 'btn btn-primary' : 'btn'}
              aria-pressed={assignmentMode === 'manual'} disabled={pending || !!draft}
              onClick={() => setAssignmentMode('manual')}>수동 지정</button>
          </div>
          {assignmentMode === 'manual' && <p className="muted" style={{ fontSize: 12 }}>
            수동 지정 대상: {robotDisplayName(selectedRobot)}. 사용 불가 상태에서도 다른 로봇으로 자동 변경되지 않습니다.</p>}
            <div role="group" aria-label="로봇 임무 지정" style={{ display: 'flex', flexWrap: 'wrap', gap: 8, marginTop: 8 }}>
              {(Object.keys(labels) as Mode[]).map(mode => <button key={mode} type="button" className="btn"
                disabled={!ready || pending || !table} onClick={() => void submit(mode)}>{labels[mode]}</button>)}
              <button type="button" className="btn"
                disabled={!ready || pending || !view?.robots.some(robot => robot.robot_id === selectedRobot && ['IDLE', 'COMPLETED', 'CANCELED'].includes(robot.mission_phase))}
                onClick={() => void home(selectedRobot)}>HOME 복귀</button>
              <button type="button" className="btn" disabled={!ready || pending || !!draft || tables.length === 0}
                title="무작위 임무는 기존처럼 바로 서빙·테이블 회수 임무만 추가하며, 배정 모드는 각 요청에 적용됩니다."
                onClick={() => void addRandomFive()}>무작위 임무 5회 추가</button>
              <button type="button" className="btn" disabled={!ready || pending || !(view?.tasks ?? []).some(task => !terminal.includes(task.status) && !task.cancel_requested)}
                onClick={() => void cancelAllTasks()}>모든 임무 취소</button>
            </div>
            <p className="muted" style={{ fontSize: 12, marginTop: 8 }}>5회 묶음은 바로 서빙·테이블 회수만 무작위 추가하며, 선택한 배정 모드를 각 요청에 적용합니다.</p>
          </>}
        </section>

        <section className="card personal-people-simulation" style={{ padding: 16 }} aria-labelledby="people-simulation-title">
          <div className="card-header"><h2 id="people-simulation-title">사람 시뮬레이션</h2><span className="badge badge-warn">Backend 연결 안 됨</span></div>
          <label>인원 수 <select disabled aria-label="사람 수"><option>1명</option>{Array.from({ length: 7 }, (_, i) => <option key={i + 2}>{i + 2}명</option>)}<option>무작위 생성</option></select></label>
          <div role="group" aria-label="사람 행동 지정" style={{ display: 'flex', flexWrap: 'wrap', gap: 8, marginTop: 8 }}>
            <button type="button" className="btn" disabled>테이블로 이동</button>
            <button type="button" className="btn" disabled>테이블에 앉은 후 로봇 호출</button>
            <button type="button" className="btn" disabled>무작위 이동</button>
          </div>
          <p role="status">ROS 사람 시뮬레이터는 <code>/person_simulator/command</code> 토픽을 제공하지만, 현재 Personal Backend에는 명령·상태 API가 없습니다. 여기서는 조작할 수 없습니다.</p>
        </section>

        <section className="card personal-status" style={{ padding: 16 }} aria-labelledby="personal-robot-status-title">
          <div className="card-header"><h2 id="personal-robot-status-title">현재 로봇 상태</h2></div>
          <div className="personal-robot-grid">
            {robotIds.map(robotId => {
              const robot = view?.robots.find(item => item.robot_id === robotId)
              const safety = view?.fleet.safety?.[robotId]
              const dynamic = view?.fleet.dynamic?.[robotId]
              const event = view?.fleet.navigation_events?.[robotId]
              const robotTasks = robotTasksById[robotId] ?? []
              return <article key={robotId} className="personal-robot-card">
                <h3>{robotDisplayName(robotId)}</h3>
                {!robot ? <p role="status">{ready ? 'Fleet 상태를 기다리는 중입니다.' : 'Fleet 연결 후 상태가 표시됩니다.'}</p> : <>
                  <p className="personal-robot-summary">{robot.mission_phase} · 통신 {robot.telemetry}</p>
                  <dl className="kv">
                    <dt>현재 임무</dt><dd>{displayTaskSerial(robot.task_id ?? robot.request_id)} · {robot.destination_id ? labelOf(robot.destination_id) : '목적지 없음'}</dd>
                    <dt>위치(map)</dt><dd>{robot.pose ? `${robot.pose.x.toFixed(2)}, ${robot.pose.y.toFixed(2)} m · yaw ${robot.pose.yaw.toFixed(2)} rad` : '미수신'}</dd>
                    <dt>주행 속도</dt><dd>{safety?.output_v === undefined ? '미제공' : `${safety.output_v.toFixed(3)} m/s`}</dd>
                    <dt>회전 속도</dt><dd>{safety?.output_w === undefined ? '미제공' : `${safety.output_w.toFixed(3)} rad/s`}</dd>
                    <dt>안전 상태</dt><dd>{displayValue(safety?.state)}</dd>
                    <dt>LiDAR / Camera</dt><dd>{displayValue(dynamic?.lidar_fresh)} / {displayValue(dynamic?.camera_fresh)}</dd>
                    <dt>감지 / 동적 안전</dt><dd>{displayValue(safety?.detector_fresh)} / {displayValue(safety?.dynamic_fresh)}</dd>
                    <dt>최근 주행 이벤트</dt><dd>{event ? `${String(event.event ?? '이벤트')} ${event.reason ? `· ${String(event.reason)}` : ''}` : '기록 없음'}</dd>
                  </dl>
                  <div className="personal-robot-tasks">
                    {robotTasks.length === 0 && <p className="muted">진행 중인 임무가 없습니다.</p>}
                    {robotTasks.map(task => {
                      const confirm = task.mission_phase === 'WAIT_LOAD' ? ['LOAD', 'kitchen', '주방 적재 확인'] :
                        task.mission_phase === 'WAIT_HANDOVER' ? ['COMPLETE', 'table', '테이블 수령 확인'] :
                        task.mission_phase === 'WAIT_COLLECTION' ? ['COLLECTED', 'table', '테이블 회수 확인'] : null
                      return <div className="personal-task-controls" key={task.task_id}>
                        <span>{displayTaskSerial(task.task_id)} · {labels[task.mode as Mode] ?? task.mode} · {labelOf(task.destination_id)} · {task.mission_phase ?? task.status}{task.recovery_state && task.recovery_state !== 'NONE' ? ' · 복구 ' + task.recovery_state : ''}</span>
                        <div className="personal-task-buttons">
                          {confirm && <button type="button" className="btn" disabled={!ready || pending || robot.telemetry !== 'FRESH' || !view?.fleet.supervisors?.[robotId]?.confirmation_pose_valid}
                            onClick={() => void signal(task, confirm[0], confirm[1])}>{confirm[2]}</button>}
                          {!terminal.includes(task.status) && <button type="button" className="btn" disabled={!ready || pending || task.cancel_requested}
                            onClick={() => void run(async () => { await request(apiClient.post('/api/tasks/' + task.task_id + '/cancel')); setMessage('취소 요청이 접수됐습니다. 실제 종료 상태를 기다립니다.') })}>임무 취소 요청</button>}
                        </div>
                      </div>
                    })}
                  </div>
                </>}
              </article>
            })}
          </div>
        </section>

        <section className="card personal-history" style={{ padding: 16 }} aria-labelledby="order-list-title">
          <div className="card-header"><h2 id="order-list-title">주문·임무 진행</h2><span className="muted">임무 번호는 배정된 로봇별 접수 순번입니다.</span></div>
          <div className="personal-history-scroll" role="region" aria-label="주문 및 임무 이력" tabIndex={0}>
            {!view?.tasks.length ? <p className="personal-history-empty">접수된 주문이 없습니다.</p> : <table className="personal-history-table">
              <thead><tr><th>임무 번호</th><th>임무</th><th>목적지</th><th>배정 방식</th><th>요청 로봇</th><th>현재 수행 로봇</th><th>상태</th><th>단계</th><th>복구 상태</th><th>전달·확인 이력</th><th>상세</th></tr></thead>
              <tbody>{view.tasks.slice().reverse().map(task => <tr key={task.task_id}>
              <td className="mono"><span title={task.task_id}>{displayTaskSerial(task.task_id)}</span></td><td>{labels[task.mode as Mode] ?? task.mode}</td><td>{labelOf(task.destination_id)}</td>
                <td>{task.assignment_mode === 'manual' ? '수동' : '자동'}</td>
                <td>{task.requested_robot_id ? robotDisplayName(task.requested_robot_id) : '—'}</td>
                <td>{task.robot_id ? robotDisplayName(task.robot_id) : '배정 대기'}</td><td>{task.status}{task.cancel_requested ? ' · 취소 확인 대기' : ''}</td>
                <td>{task.mission_phase ?? '—'}</td><td>{task.recovery_state ?? 'NONE'}</td>
                <td>{task.submission}{task.signals?.map(item => <div key={item.action}>{item.action}: {item.submission}{item.reply?.error ? ` · ${item.reply.error}` : ''}</div>)}</td>
                <td>{task.manual_intervention ? <div role="alert">
                  관리자 개입 필요 · {task.manual_intervention.reason ?? task.detail ?? '원인 미제공'}
                  {task.manual_intervention.loaded ? ' · 음식 적재됨' : ' · 음식 적재 전'}
                  {task.manual_intervention.position ? ' · 위치 ' + task.manual_intervention.position.map(v => Number(v).toFixed(2)).join(', ') : ''}
                </div> : task.detail ?? (task.recovery_history?.slice(-2).map(item => item.event + (item.reason ? ': ' + item.reason : '')).join(' · ') || '—')}</td>
              </tr>)}</tbody>
            </table>}
          </div>
        </section>
      </div>

      <section className="card robot-map personal-map" aria-label="실시간 지도와 로봇 위치">
        <div className="card-header"><h2>실시간 지도</h2><span className="muted">저장 지도 · Fleet 위치</span></div>
        <div style={{ flex: 1, minHeight: 0, display: 'flex' }}><FleetMap /></div>
      </section>
    </div>
  </div>
}



