"""Reajusta la PATADA que ya sabe patear (pose2_g49, 30 numeros) para que patee con la tabla rodando sin frenarla.
Cada prueba: bajada con tutor (cuello arriba) -> el control de siempre (patada p + subida cma-30 + andar e8), igual que baja_y_patea.
Nota = queda arriba andando al final (20) + aptitud del viejo (0-40) + la tabla no se frena al patear (0-20) + gana velocidad (0-10).
    python evolucion/cma_patada_rodando.py <seg> <salida> ciclo_a.npz ...   (CMA_PRUEBA=1: una sola nota con la patada de siempre)"""
import os, sys, json, math, time, numpy as np
sys.path[:0] = ['evolucion', '.']
os.environ.update(dict(SEG_PAT='9999', VEL_MIN='0.38', CABEZA_FIJA='1.0', MANO_GATE='0', SEG_ANDAR='3', SOLTAR='1.5', MANO_KP='400', MANO_KR='1', MANO_CAMINA='1', INCLIN='30', SEGUIR='1')); os.environ.setdefault('PEDIDO', '1.2')
os.environ.setdefault('ANDAR', 'salidas/cambio-gpu-andar-e8/salida/andar_mejor_cpu.zip')
import mujoco, motor, combinado as C, cambio_cma as Cm, tutor_fuerte_lib as T
from motor import POSE_CASA
PAT0 = np.array(json.load(open(os.environ.get('PAT', 'evolucion/pose2_g49.json')))['p'])
Q30 = np.array(json.load(open(os.environ.get('Q30', 'salidas/cambio-gpu-cma-30/salida/mejor_cpu.json')))['p'])
REC = os.environ.get('REC', 'salidas/ent-skate-doblar-a-los-dos-lados-1030-0017/receta.json'); ANIM = os.environ.get('ANIM9', 'salidas/subir-a-andar-v9.npz')
_st = motor.Escenario.step; cur = {'Q': []}


def paso(self, a):
    r = _st(self, a); cur['Q'].append(self.d.qpos.copy()); return r


motor.Escenario.step = paso
_CAB = [None]; _BAJ = {}


def pasada(f, pat, devolver_q=False, q30=None):
    q30 = Q30 if q30 is None else q30
    Z = np.load(f); Q = Z['qpos']; fases = Z['fases']; cur['Q'] = []
    E, o = C.armar(0, False); m, d = E.m, E.d; E.base = C.Quieta(); E.off_postura = None
    sk = E.piezas['skate']['cuerpo']; tr = E.tronco; M = float(m.body_subtreemass[tr]); MB = float(m.body_subtreemass[sk]); dr = mujoco.MjData(m)
    if _CAB[0] is None: _CAB[0] = np.load(ANIM)['qpos'][-1][E.qa[5:9]]
    CAB = _CAB[0]
    d.qpos[:] = Q[0]; d.qvel[:] = 0; mujoco.mj_forward(m, d); E.objetivo = d.qpos[E.qa].copy(); E.accion = E.objetivo - POSE_CASA; st = {}

    def ref(k):
        dr.qpos[:] = Q[min(k, len(Q) - 1)]; mujoco.mj_kinematics(m, dr)
        return dr.xpos[tr].copy(), dr.xmat[tr].reshape(3, 3).copy(), dr.xpos[sk].copy(), dr.xmat[sk].reshape(3, 3).copy()
    _mot = E._motores

    def mot():
        _mot(); pt, Rt, pb, Rb = st['ref']; v = np.zeros(6); vs = np.zeros(6)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, tr, v, 0); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, sk, vs, 0)
        d.xfrc_applied[tr, :3] = M * (400 * (pt - d.xpos[tr]) - 28 * (v[3:] - st['vref'])); d.xfrc_applied[tr, 3:] = T.rot_err(d.xmat[tr].reshape(3, 3), Rt) - 2.0 * math.sqrt(0.002) * v[:3]
        eb = pb - d.xpos[sk]; eb[2] = 0.0; d.xfrc_applied[sk, :3] = MB * (200 * eb - 1.4 * math.sqrt(200) * (vs[3:] - st['vrefb']) * np.array([1, 1, 0]))
    E._motores = mot
    if f in _BAJ: est, Qb, vb = _BAJ[f]; d.qpos[:] = est[0]; d.qvel[:] = est[1]; E.objetivo = est[2].copy(); E.accion = est[3].copy(); mujoco.mj_forward(m, d); Qb = list(Qb)
    else:
      for k in range(fases[1]):      # (la bajada con el tutor; el cuello queda arriba)
        r1, r0 = ref(k + 1), ref(k); st['ref'] = r1; st['vref'] = (r1[0] - r0[0]) / 0.02; st['vrefb'] = (r1[2] - r0[2]) / 0.02
        a_ = np.clip((Q[k + 1][E.qa] - POSE_CASA) / 0.3, -4, 4); w_ = min(1.0, k / 25.0); a_[5:9] = (1 - w_) * a_[5:9] + w_ * (CAB - POSE_CASA[5:9]) / 0.3
        E.step(a_)
      g_ = ref(fases[1]); relp = g_[3].T @ (g_[0] - g_[2]); relR = g_[3].T @ g_[1]
      for j in range(int(float(os.environ.get('ASENTAR', 0)) * 50)):      # (acomodar SOBRE la tabla que rueda, sin frenarla)
        Rs_ = d.xmat[sk].reshape(3, 3); vb_ = d.qvel[E.piezas['skate']['v']: E.piezas['skate']['v'] + 3].copy()
        st['ref'] = (d.xpos[sk] + Rs_ @ relp, Rs_ @ relR, d.xpos[sk].copy(), Rs_); st['vref'] = vb_; st['vrefb'] = vb_
        a_ = np.clip((Q[fases[1]][E.qa] - POSE_CASA) / 0.3, -4, 4); a_[5:9] = (CAB - POSE_CASA[5:9]) / 0.3; E.step(a_)
      d.xfrc_applied[:] = 0.0; est = (d.qpos.copy(), d.qvel.copy(), E.objetivo.copy(), E.accion.copy()); Qb = list(cur['Q'])
      vb = 0.0; _BAJ[f] = (est, list(Qb), vb)      # (la bajada no depende de la patada: se hace una sola vez por pasada)
    d.xfrc_applied[:] = 0.0; cur['Q'] = []
    _armar = C.armar

    def armar(s=0, variar=False, receta=None):
        E2, o2 = _armar(s, False, receta); E2.d.qpos[:] = est[0]; E2.d.qvel[:] = est[1]; E2.objetivo = est[2].copy(); E2.accion = est[3].copy(); mujoco.mj_forward(E2.m, E2.d)
        TF = float(os.environ.get('SOLTAR_TUTOR', 1.0)); d2 = E2.d; _m2 = E2._motores; t0 = E2.t

        def mot2():      # (el tutor acompana la patada y se suelta en TF s; una vez suelto no vuelve)
            _m2()
            if st.get('limpio'): return
            k = fases[1] + (E2.t - t0); ay = max(0.0, 1.0 - (E2.t - t0) / (50 * TF))
            if ay <= 0: d2.xfrc_applied[sk] = 0.0; d2.xfrc_applied[tr] = 0.0; st['limpio'] = True; return
            r1, r0 = ref(k + 1), ref(k); pt, Rt, pb, Rb = r1; v = np.zeros(6); vs = np.zeros(6)
            mujoco.mj_objectVelocity(m, d2, mujoco.mjtObj.mjOBJ_BODY, tr, v, 0); mujoco.mj_objectVelocity(m, d2, mujoco.mjtObj.mjOBJ_BODY, sk, vs, 0)
            d2.xfrc_applied[tr, :3] = ay * M * (400 * (pt - d2.xpos[tr]) - 28 * (v[3:] - (r1[0] - r0[0]) / 0.02)); d2.xfrc_applied[tr, 3:] = ay * (T.rot_err(d2.xmat[tr].reshape(3, 3), Rt) - 0.09 * v[:3])
            eb = pb - d2.xpos[sk]; eb[2] = 0.0; d2.xfrc_applied[sk, :3] = ay * MB * (200 * eb - 20 * (vs[3:] - (r1[2] - r0[2]) / 0.02) * np.array([1, 1, 0]))
        E2._motores = mot2; return E2, o2
    C.armar = armar
    if isinstance(pat, tuple):      # (dos patadas: (lenta, rapida, umbral m/s); elige por la velocidad de la tabla al apoyar el pie)
        PP_ = []
        for q in Qb[-21:]:
            dr.qpos[:] = q; mujoco.mj_kinematics(m, dr); PP_.append(dr.xpos[sk][:2].copy())
        v0_ = float(np.median(np.linalg.norm(np.diff(np.array(PP_), axis=0), axis=1) / 0.02)); pat = pat[1] if v0_ > pat[2] else pat[0]
    try: fa = Cm.aptitud(q30, REC, pat, ANIM, semillas=(0,), ayuda=0.25, seg_pat=9999.0, grabar=True)[0]
    finally: C.armar = _armar
    QT = np.array(Qb + cur['Q']); nb = len(Qb); P = []
    for q in QT[max(0, nb - 25):]:
        d.qpos[:] = q; mujoco.mj_kinematics(m, d); P.append(d.xpos[sk][:2].copy())
    v = np.linalg.norm(np.diff(np.array(P), axis=0), axis=1) / 0.02; v = np.array([x for x in v])
    vb = float(np.median(v[:20]))      # (la velocidad por la posicion, cuadro a cuadro: qvel daba cualquier cosa; el cuadro repetido del traspaso no cuenta)
    v = v[25:]; v = np.convolve(v, np.ones(5) / 5, mode='valid')
    d.qpos[:] = QT[-1]; mujoco.mj_kinematics(m, d); rel = d.xmat[sk].reshape(3, 3).T @ (d.xpos[tr] - d.xpos[sk])
    arriba = bool(abs(rel[0]) < 0.1 and abs(rel[1]) < 0.1 and rel[2] > 0.09)
    vmin = float(v[:75].min()) if len(v) > 75 else 0.0; vfin = float(v[-50:].mean()) if len(v) > 50 else 0.0
    vr = max(vb, float(Z['v_tabla']) if 'v_tabla' in Z.files else 0.0)      # (la velocidad que traia ANTES de bajar: la patada no tiene que perderla)
    nota = 40.0 * arriba + fa + arriba * (10.0 * min(1.0, vmin / max(vr, 0.05)) + 10.0 * min(1.0, max(0.0, (vfin - vr) / 0.3)))      # (v2: terminar arriba manda; no frenar y ganar velocidad solo cuentan si termino arriba)
    det = dict(arriba=arriba, apt=int(round(fa)), v_bajada=round(vb, 2), v_min_patea=round(vmin, 2), v_fin=round(vfin, 2))
    return (nota, det, QT, nb) if devolver_q else (nota, det)


SOBRE = os.environ.get('CMA_SOBRE', 'patada')      # ('subida': lo que se ajusta son los 39 numeros de la subida cma-30; las patadas quedan fijas)
PATS = None
if SOBRE == 'subida':
    PATS = (PAT0, np.array(json.load(open(os.environ.get('PAT_RAPIDA', 'salidas/datos-ciclo/cadena/patada-r28.json')))['p']), float(os.environ.get('UMBRAL', 0.22)))


def nota_de(args):
    p, ciclos = args; t = [pasada(f, PATS, q30=p) if SOBRE == 'subida' else pasada(f, p) for f in ciclos]; return float(np.mean([x[0] for x in t])), [x[1] for x in t]


if __name__ == '__main__':
    SEG, SAL, CIC = float(sys.argv[1]), sys.argv[2], sys.argv[3:]; os.makedirs(SAL, exist_ok=True)
    if os.environ.get('CMA_PRUEBA'):
        t0 = time.time(); n, det = nota_de((Q30 if SOBRE == 'subida' else PAT0, CIC)); print('de arranque: nota %.1f' % n, det, '%.0f s' % (time.time() - t0)); sys.exit()
    import cma
    from multiprocessing import Pool
    X0 = np.array(json.load(open(os.environ['DESDE']))['p']) if os.environ.get('DESDE') else (Q30 if SOBRE == 'subida' else PAT0)
    es = cma.CMAEvolutionStrategy(X0, float(os.environ.get('SIGMA', 0.15)), {'popsize': int(os.environ.get('POB', 8)), 'seed': int(os.environ.get('SEMILLA', 1)), 'verbose': -9}); t0 = time.time(); g = 0
    with Pool(max(1, min(4, os.cpu_count() or 1))) as pool:
        n0, d0 = nota_de((X0, CIC)); print('patada de arranque: nota %.1f' % n0, d0, flush=True); mejor = (n0, X0, d0)
        json.dump({'p': [float(v) for v in X0], 'nota': n0, 'detalle': d0}, open(os.path.join(SAL, 'subida_rodando.json' if SOBRE == 'subida' else 'patada_rodando.json'), 'w'))
        while time.time() - t0 < SEG:
            X = es.ask(); R = pool.map(nota_de, [(x, CIC) for x in X]); es.tell(X, [-r[0] for r in R]); g += 1; i = int(np.argmax([r[0] for r in R]))
            if R[i][0] > mejor[0]:
                mejor = (R[i][0], X[i], R[i][1]); json.dump({'p': [float(v) for v in X[i]], 'nota': R[i][0], 'detalle': R[i][1]}, open(os.path.join(SAL, 'subida_rodando.json' if SOBRE == 'subida' else 'patada_rodando.json'), 'w'))
            print('generacion %d · %.0f s · mejor de la tanda %.1f · mejor %.1f' % (g, time.time() - t0, R[i][0], mejor[0]), mejor[2], flush=True)
