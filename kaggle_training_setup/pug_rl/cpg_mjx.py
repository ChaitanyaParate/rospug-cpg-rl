import jax
import jax.numpy as jnp
from typing import Tuple, Dict
import numpy as np

# Fixed parameters (Drones 2024 paper §2.2)
CPG_ALPHA   = 10.0   # limit-cycle convergence speed
CPG_K_INTER = 0.15   # inter-leg coupling gain
CPG_K_INTRA = 0.5    # intra-leg thigh↔calf coupling gain

# Unit CPG output
CPG_A = jnp.ones(12)
CPG_B = jnp.zeros(12)

# Same gaits from visualize_gaits.py
GAITS = [
    {'name': 'Trot',   'gait_id': 1, 'period': 0.50},
    {'name': 'Amble',  'gait_id': 2, 'period': 0.70},
    {'name': 'Walk',   'gait_id': 3, 'period': 0.72}
]

def build_coupling_matrices(gait_id: int) -> Tuple[jnp.ndarray, jnp.ndarray]:
    """
    Returns (cos_inter, sin_inter) matrices for the given gait_id.
    Computed statically via numpy, then converted to JAX arrays.
    """
    phi = np.zeros((12, 12))
    adj = np.zeros((12, 12))

    # Thigh indices
    LF_t, LB_t, RF_t, RB_t = 1, 4, 7, 10

    if gait_id == 1:
        phase = {LF_t: 0.0, LB_t: np.pi, RF_t: np.pi, RB_t: 0.0}
        thighs = [LF_t, LB_t, RF_t, RB_t]
        inter = {(i, j): phase[j] - phase[i] for i in thighs for j in thighs if i < j}
    else:
        # Amble / Walk
        phase = {LF_t: 0.0, RB_t: np.pi/2, RF_t: np.pi, LB_t: 3*np.pi/2}
        thighs = [LF_t, LB_t, RF_t, RB_t]
        inter = {(i, j): phase[j] - phase[i] for i in thighs for j in thighs if i < j}

    for (i, j), p in inter.items():
        phi[i, j] = p
        phi[j, i] = -p
        adj[i, j] = 1
        adj[j, i] = 1

    # Intra-leg coupling (Thigh -> Calf)
    for h, t, c in [(0, 1, 2), (3, 4, 5), (6, 7, 8), (9, 10, 11)]:
        phi[t, c] = -np.pi/2
        phi[c, t] = np.pi/2
        adj[t, c] = 1
        adj[c, t] = 1

    cos_inter = adj * np.cos(phi) * CPG_K_INTER
    sin_inter = adj * np.sin(phi) * CPG_K_INTER

    # Scale intra-leg coupling
    scale = CPG_K_INTRA / max(CPG_K_INTER, 1e-9)
    for h, t, c in [(0, 1, 2), (3, 4, 5), (6, 7, 8), (9, 10, 11)]:
        cos_inter[t, c] *= scale
        cos_inter[c, t] *= scale
        sin_inter[t, c] *= scale
        sin_inter[c, t] *= scale

    np.fill_diagonal(cos_inter, 0.0)
    np.fill_diagonal(sin_inter, 0.0)
    
    return jnp.array(cos_inter), jnp.array(sin_inter)

def get_init_state(gait_id: int) -> Tuple[jnp.ndarray, jnp.ndarray]:
    """
    Returns initial (x, y) state seeded ON the limit cycle for the given gait.
    """
    x = np.zeros(12)
    y = np.zeros(12)
    
    LF_h, LB_h, RF_h, RB_h = 0, 3, 6, 9
    LF_t, LB_t, RF_t, RB_t = 1, 4, 7, 10
    LF_c, LB_c, RF_c, RB_c = 2, 5, 8, 11

    if gait_id == 1:   # Trot
        ph = {LF_t: 0.0, RB_t: 0.0, RF_t: np.pi, LB_t: np.pi}
        calf_ph = {LF_c: 0.0, RB_c: 0.0, RF_c: np.pi, LB_c: np.pi}
        hip_ph = {LF_h: np.pi/2, RB_h: np.pi/2, RF_h: 3*np.pi/2, LB_h: 3*np.pi/2}
    else:           # Amble / Walk
        ph = {LF_t: 0.0, RB_t: np.pi/2, RF_t: np.pi, LB_t: 3*np.pi/2}
        calf_ph = {LF_c: 0.0, RB_c: np.pi/2, RF_c: np.pi, LB_c: 3*np.pi/2}
        hip_ph = {LF_h: np.pi/2, RB_h: np.pi, RF_h: 3*np.pi/2, LB_h: 0.0}

    for idx, p0 in {**ph, **calf_ph, **hip_ph}.items():
        # CPG_A is 1.0, so r0 = 1.0
        x[idx] = np.cos(p0)
        y[idx] = np.sin(p0)
        
    return jnp.array(x), jnp.array(y)

# Precompute globals for use in JAX functions
TROT_COS_INTER, TROT_SIN_INTER = build_coupling_matrices(1)
WALK_COS_INTER, WALK_SIN_INTER = build_coupling_matrices(3)

TROT_OMEGA = 2 * jnp.pi / GAITS[0]['period']
WALK_OMEGA = 2 * jnp.pi / GAITS[2]['period']

@jax.jit
def cpg_step(x: jnp.ndarray, y: jnp.ndarray, omega: jnp.ndarray, dt: float, cos_inter: jnp.ndarray, sin_inter: jnp.ndarray) -> Tuple[jnp.ndarray, jnp.ndarray]:
    """
    JAX-compiled Euler integration step of the CPG oscillator network.
    Returns (next_x, next_y).
    """
    Y = y - CPG_B
    r2 = x**2 + Y**2

    # Core dynamics
    dx = CPG_ALPHA * (CPG_A**2 - r2) * x - omega * Y
    dy = CPG_ALPHA * (CPG_A**2 - r2) * Y + omega * x

    # Inter/Intra-leg coupling
    dx = dx + jnp.dot(cos_inter, x) - jnp.dot(sin_inter, Y)
    dy = dy + jnp.dot(sin_inter, x) + jnp.dot(cos_inter, Y)

    next_x = x + dx * dt
    next_y = y + dy * dt

    return next_x, next_y
