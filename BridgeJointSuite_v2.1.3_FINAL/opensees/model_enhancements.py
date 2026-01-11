# -*- coding: utf-8 -*-
"""
OpenSees Model Enhancement Functions
OpenSees Model Enhancement Functions

This file contains helper functions for correcting scientific errors in the model.
"""

import math
from typing import Dict, Tuple, List


# ============================================================
# 1. MANDER MODEL FOR CONFINED CONCRETE
# ============================================================

def calculate_mander_confined_concrete(
    fc: float,
    fy_transverse: float,
    rho_s: float,
    s: float,
    bc: float,
    dc: float
) -> Dict[str, float]:
    """
    Calculate confined concrete properties using Mander model (1988)
    
    Parameters
    ----------
    fc : float
        Unconfined concrete compressive strength (MPa) - positive value
    fy_transverse : float
        Stirrup yield strength (MPa)
    rho_s : float
        Volumetric transverse reinforcement ratio
    s : float
        Stirrup spacing (mm)
    bc : float
        Confined core width (mm) - center to center of stirrup
    dc : float
        Confined core depth (mm)
    
    Returns
    -------
    dict
        Computed values: fcc, epsc0_conf, epscu_conf, Ec, fl, ke, fcc_ratio
    
    References
    ----------
    Mander, J.B., Priestley, M.J.N., and Park, R. (1988). 
    "Theoretical Stress-Strain Model for Confined Concrete."
    Journal of Structural Engineering, ASCE, 114(8), 1804-1826.
    """
    fc = abs(fc)
    
    if fc <= 0 or rho_s <= 0:
        # Return unconfined values
        Ec = 4700 * math.sqrt(fc) if fc > 0 else 25000
        return {
            'fcc': fc,
            'epsc0_conf': 0.002,
            'epscu_conf': 0.003,
            'Ec': Ec,
            'fl': 0,
            'ke': 1.0,
            'fcc_ratio': 1.0
        }
    
    # --- Calculate effectiveness coefficient (for rectangular sections) ---
    s_clear = max(s - 10, 5)  # clear spacing
    ke_s = (1 - s_clear / (2 * bc)) * (1 - s_clear / (2 * dc))
    ke = max(0.5, min(1.0, ke_s))
    
    # --- Effective lateral pressure ---
    fl = 0.5 * ke * rho_s * fy_transverse
    fl_ratio = fl / fc
    
    # --- Confined concrete strength ---
    if fl_ratio > 0.01:
        # Mander equation
        fcc_ratio = -1.254 + 2.254 * math.sqrt(1 + 7.94 * fl_ratio) - 2 * fl_ratio
    else:
        # Linear approximation for light confinement
        fcc_ratio = 1.0 + 4.1 * fl_ratio
    
    fcc_ratio = max(1.0, fcc_ratio)  # Cannot be less than unconfined
    fcc = fc * fcc_ratio
    
    # --- Modulus of elasticity ---
    Ec = 4700 * math.sqrt(fc)  # MPa
    
    # --- Strains ---
    epsc0 = 0.002  # Peak strain for unconfined concrete
    
    # Peak strain for confined concrete
    epsc0_conf = epsc0 * (1 + 5 * (fcc_ratio - 1))
    
    # Ultimate strain (based on steel strain capacity)
    rho_s_eff = ke * rho_s
    epscu_conf = 0.004 + 1.4 * rho_s_eff * fy_transverse * 0.1 / fcc
    epscu_conf = max(epscu_conf, 0.006)  # Minimum
    epscu_conf = min(epscu_conf, 0.05)   # Maximum reasonable
    
    return {
        'fcc': fcc,
        'epsc0_conf': epsc0_conf,
        'epscu_conf': epscu_conf,
        'Ec': Ec,
        'fl': fl,
        'ke': ke,
        'fcc_ratio': fcc_ratio
    }


def calculate_stirrup_ratio(
    dia_st: float,
    s: float,
    bc: float,
    dc: float,
    n_legs_b: int = 2,
    n_legs_d: int = 2
) -> float:
    """
    Calculate volumetric transverse reinforcement ratio
    
    Parameters
    ----------
    dia_st : float
        Stirrup diameter (mm)
    s : float
        Stirrup spacing (mm)
    bc : float
        Confined core width (mm)
    dc : float
        Confined core depth (mm)
    n_legs_b : int
        Number of legs in width direction
    n_legs_d : int
        Number of legs in depth direction
    
    Returns
    -------
    float
        Transverse reinforcement ratio ρs
    """
    As_st = math.pi * (dia_st ** 2) / 4.0
    
    # Total stirrup area per spacing
    Ash_b = n_legs_b * As_st  # In b-direction
    Ash_d = n_legs_d * As_st  # In d-direction
    
    # Volumetric ratio
    rho_s = (Ash_b / (dc * s) + Ash_d / (bc * s))
    
    return rho_s


# ============================================================
# 2. BOLT MATERIAL PARAMETERS
# ============================================================

def calculate_bolt_pinching_params(
    d_bolt: float,
    t_plate: float,
    fy_bolt: float,
    Es_bolt: float = 210000.0,
    gap_clearance: float = 1.5
) -> Dict[str, float]:
    """
    Calculate bolt material parameters with Pinching behavior
    
    Parameters
    ----------
    d_bolt : float
        Bolt diameter (mm)
    t_plate : float
        Plate thickness (mm)
    fy_bolt : float
        Bolt yield strength (MPa)
    Es_bolt : float
        Bolt elastic modulus (MPa)
    gap_clearance : float
        Hole clearance (mm) - typically 1.5-2.0 mm
    
    Returns
    -------
    dict
        Pinching4 parameters: d1-d4, f1-f4, pinch params
    """
    # Bolt area
    Ab = math.pi * (d_bolt ** 2) / 4.0
    
    # Shear modulus
    G_bolt = Es_bolt / (2.0 * (1.0 + 0.30))
    
    # --- Stiffness values ---
    # Gap stiffness (very small)
    k_gap = 1e-3  # N/mm
    
    # Bearing stiffness (EC3 approach)
    k_bearing = 1.2 * Es_bolt * d_bolt * t_plate / (4.0 * d_bolt)
    k_bearing = max(k_bearing, 1000)  # Minimum
    
    # Post-yield stiffness
    k_post = 0.02 * k_bearing
    
    # --- Strength values ---
    Vy = 0.6 * fy_bolt * Ab  # Shear yield
    fu_bolt = 1.25 * fy_bolt  # Ultimate strength estimate
    Vu = 0.6 * fu_bolt * Ab   # Shear ultimate
    
    # --- Displacement points ---
    d1 = gap_clearance
    f1 = k_gap * d1
    
    d2 = d1 + Vy / k_bearing
    f2 = Vy
    
    d3 = d2 + (Vu - Vy) / k_post
    f3 = Vu
    
    d4 = d3 * 1.5
    f4 = 0.8 * Vu  # 20% degradation
    
    # --- Pinching parameters ---
    pinchX = 0.8
    pinchY = 0.2
    damage1 = 0.0
    damage2 = 0.0
    beta = 0.0
    
    return {
        'd1': d1, 'f1': f1,
        'd2': d2, 'f2': f2,
        'd3': d3, 'f3': f3,
        'd4': d4, 'f4': f4,
        'k_bearing': k_bearing,
        'k_post': k_post,
        'Vy': Vy,
        'Vu': Vu,
        'pinchX': pinchX,
        'pinchY': pinchY,
        'damage1': damage1,
        'damage2': damage2,
        'beta': beta,
        'gap_clearance': gap_clearance
    }


def generate_pinching4_tcl(mat_tag: int, params: Dict[str, float]) -> str:
    """
    Generate Tcl code for Pinching4 material
    
    Parameters
    ----------
    mat_tag : int
        Material ID
    params : dict
        Parameters from calculate_bolt_pinching_params
    
    Returns
    -------
    str
        Tcl code
    """
    tcl = f"""# Bolt Material with Pinching behavior (tag={mat_tag})
# Gap clearance: {params['gap_clearance']:.2f} mm
# Bearing stiffness: {params['k_bearing']:.0f} N/mm
# Yield force: {params['Vy']:.0f} N, Ultimate: {params['Vu']:.0f} N
uniaxialMaterial Pinching4 {mat_tag} \\
    {params['f1']:.6g} {params['d1']:.6g} {params['f2']:.6g} {params['d2']:.6g} \\
    {params['f3']:.6g} {params['d3']:.6g} {params['f4']:.6g} {params['d4']:.6g} \\
    {-params['f1']:.6g} {-params['d1']:.6g} {-params['f2']:.6g} {-params['d2']:.6g} \\
    {-params['f3']:.6g} {-params['d3']:.6g} {-params['f4']:.6g} {-params['d4']:.6g} \\
    {params['pinchX']:.4g} {params['pinchY']:.4g} {params['pinchX']:.4g} {params['pinchY']:.4g} \\
    {params['damage1']:.4g} {params['damage2']:.4g} {params['damage1']:.4g} {params['damage2']:.4g} {params['beta']:.4g}
"""
    return tcl


# ============================================================
# 3. MATERIAL VALUE CONVERSION
# ============================================================

CONVERSION_FACTORS = {
    "concrete": {
        "nominal_to_expected": 1.30,
        "expected_to_nominal": 1/1.30,
    },
    "rebar": {
        "nominal_to_expected": 1.15,
        "expected_to_nominal": 1/1.15,
    },
    "plate": {
        "nominal_to_expected": 1.10,
        "expected_to_nominal": 1/1.10,
    },
    "bolt": {
        "nominal_to_expected": 1.10,
        "expected_to_nominal": 1/1.10,
    }
}


def convert_material_strength(
    value: float,
    material_type: str,
    from_type: str,
    to_type: str
) -> float:
    """
    Convert strength values between different types
    
    Parameters
    ----------
    value : float
        Input value
    material_type : str
        Material type: "concrete", "rebar", "plate", "bolt"
    from_type : str
        Source type: "nominal", "expected", "measured"
    to_type : str
        Target type: "nominal", "expected", "measured"
    
    Returns
    -------
    float
        Converted value
    
    References
    ----------
    - ASCE 41-17: Seismic Evaluation and Retrofit
    - Eurocode 2/3: Expected values for validation
    """
    if from_type == to_type:
        return value
    
    if from_type == "measured" or to_type == "measured":
        return value  # Measured values used as-is
    
    factors = CONVERSION_FACTORS.get(material_type, {})
    
    if from_type == "nominal" and to_type == "expected":
        factor = factors.get("nominal_to_expected", 1.0)
    elif from_type == "expected" and to_type == "nominal":
        factor = factors.get("expected_to_nominal", 1.0)
    else:
        factor = 1.0
    
    return value * factor


# ============================================================
# 4. EFFECTIVE WIDTH (SHEAR LAG)
# ============================================================

def effective_width_ec4(
    bp: float,
    Le: float,
    location: str = "midspan"
) -> float:
    """
    Calculate effective plate width per EC4
    
    Parameters
    ----------
    bp : float
        Total plate width (mm)
    Le : float
        Effective span length (mm)
    location : str
        Location: "midspan" or "support"
    
    Returns
    -------
    float
        Effective width (mm)
    
    References
    ----------
    EN 1994-1-1:2004 Clause 5.4.1.2
    """
    if location.lower() == "support":
        # At internal support (hogging moment region)
        Le_eff = Le * 0.25
    else:
        # At midspan (sagging moment region)
        Le_eff = Le * 0.85
    
    # bei = min(Le/8, bi)
    bi = bp / 2.0  # Half width on each side
    bei = min(Le_eff / 8.0, bi)
    
    # Effective width
    b_eff = 2.0 * bei
    
    # Cannot exceed total width
    b_eff = min(b_eff, bp)
    
    return b_eff


# ============================================================
# 5. PLASTIC HINGE LENGTH
# ============================================================

def plastic_hinge_length_priestley(
    L: float,
    h: float,
    db: float,
    fy: float
) -> float:
    """
    Calculate plastic hinge length per Priestley (2007)
    
    Lp = 0.08*L + 0.022*db*fy
    
    Parameters
    ----------
    L : float
        Shear span (mm)
    h : float
        Section depth (mm)
    db : float
        Longitudinal rebar diameter (mm)
    fy : float
        Rebar yield strength (MPa)
    
    Returns
    -------
    float
        Plastic hinge length Lp (mm)
    
    References
    ----------
    Priestley, M.J.N., Calvi, G.M., and Kowalsky, M.J. (2007).
    "Displacement-Based Seismic Design of Structures." IUSS Press.
    """
    Lp = 0.08 * L + 0.022 * db * fy
    
    # Minimum constraint
    Lp = max(Lp, 0.5 * h)
    
    return Lp


def plastic_hinge_length_paulay(
    L: float,
    h: float
) -> float:
    """
    Calculate plastic hinge length per Paulay & Priestley (1992)
    
    Lp = 0.5*h + 0.05*L
    
    Parameters
    ----------
    L : float
        Shear span (mm)
    h : float
        Section depth (mm)
    
    Returns
    -------
    float
        Plastic hinge length Lp (mm)
    """
    Lp = 0.5 * h + 0.05 * L
    return Lp


# ============================================================
# 6. BOND-SLIP PARAMETERS
# ============================================================

def bond_slip_zhao_sritharan(
    db: float,
    fy: float,
    fc: float
) -> Dict[str, float]:
    """
    Calculate Bond-Slip parameters per Zhao & Sritharan (2007)
    
    Parameters
    ----------
    db : float
        Bar diameter (mm)
    fy : float
        Yield strength (MPa)
    fc : float
        Concrete strength (MPa) - positive value
    
    Returns
    -------
    dict
        sy, su, fy, fu, b
    
    References
    ----------
    Zhao, J. and Sritharan, S. (2007). "Modeling of Strain Penetration 
    Effects in Fiber-Based Analysis of Reinforced Concrete Structures."
    ACI Structural Journal, 104(2), 133-141.
    """
    fc = abs(fc)
    
    # Slip at yield (empirical formula)
    sy = 2.54 * (db / 8.437) ** 2 * (fy / 413.7) ** 0.5 * (fc / 34.48) ** (-0.25)
    sy = max(0.1, min(3.0, sy))  # Reasonable bounds (mm)
    
    # Slip at ultimate
    su = 30.0 * sy  # mm
    
    # Ultimate strength
    fu = 1.2 * fy
    
    # Hardening ratio
    b_slip = 0.4
    
    return {
        'sy': sy,
        'su': su,
        'fy': fy,
        'fu': fu,
        'b': b_slip,
        'db': db
    }


# ============================================================
# 7. SHEAR SECTION PROPERTIES
# ============================================================

def section_shear_stiffness(
    G: float,
    A: float,
    shape: str = "rectangle"
) -> float:
    """
    Calculate section shear stiffness
    
    Parameters
    ----------
    G : float
        Shear modulus (MPa)
    A : float
        Section area (mm²)
    shape : str
        Section shape: "rectangle", "circle", "I-section"
    
    Returns
    -------
    float
        Shear stiffness GA (N)
    """
    shape_factors = {
        "rectangle": 5.0/6.0,  # 0.833
        "circle": 0.9,
        "I-section": 1.0,  # Use web area directly
    }
    
    kappa = shape_factors.get(shape.lower(), 5.0/6.0)
    
    return kappa * G * A


def concrete_shear_modulus(Ec: float, nu: float = 0.2) -> float:
    """
    Calculate concrete shear modulus
    
    G = Ec / (2 * (1 + ν))
    
    Parameters
    ----------
    Ec : float
        Elastic modulus (MPa)
    nu : float
        Poisson's ratio (default 0.2)
    
    Returns
    -------
    float
        Shear modulus G (MPa)
    """
    return Ec / (2.0 * (1.0 + nu))


# ============================================================
# 8. FIBER DISCRETIZATION
# ============================================================

def smart_fiber_count(
    h: float,
    b: float,
    n_bars: int = 4,
    dia_bar: float = 20.0,
    analysis_type: str = "monotonic"
) -> Tuple[int, int]:
    """
    Determine optimal fiber count based on section geometry
    
    Parameters
    ----------
    h : float
        Section depth (mm)
    b : float
        Section width (mm)
    n_bars : int
        Number of rebar bars
    dia_bar : float
        Rebar diameter (mm)
    analysis_type : str
        Analysis type: "monotonic" or "cyclic"
    
    Returns
    -------
    tuple
        (nfY, nfZ)
    """
    # Base values
    nfY_base = max(20, int(h / 15))
    nfZ_base = max(16, int(b / 12))
    
    # Adjust for reinforcement ratio
    A_bar = math.pi * (dia_bar / 2) ** 2
    rho = n_bars * A_bar / (b * h)
    
    if rho > 0.02:  # Heavy reinforcement
        nfY_base = int(nfY_base * 1.3)
        nfZ_base = int(nfZ_base * 1.2)
    
    # Adjust for analysis type
    if analysis_type.lower() == "cyclic":
        nfY_base = int(nfY_base * 1.2)
        nfZ_base = int(nfZ_base * 1.2)
    
    # Apply limits
    nfY = max(20, min(48, nfY_base))
    nfZ = max(16, min(40, nfZ_base))
    
    return nfY, nfZ


# ============================================================
# TESTING
# ============================================================

if __name__ == "__main__":
    # Test Mander model
    print("=" * 60)
    print("Testing Mander Confined Concrete Model")
    print("=" * 60)
    
    mander = calculate_mander_confined_concrete(
        fc=30.0,
        fy_transverse=400.0,
        rho_s=0.01,
        s=150.0,
        bc=180.0,
        dc=430.0
    )
    
    print(f"f'c = 30 MPa (unconfined)")
    print(f"f'cc = {mander['fcc']:.2f} MPa (confined)")
    print(f"Ratio = {mander['fcc_ratio']:.3f}")
    print(f"ε_cc = {mander['epsc0_conf']:.5f}")
    print(f"ε_cu = {mander['epscu_conf']:.5f}")
    print()
    
    # Test bolt parameters
    print("=" * 60)
    print("Testing Bolt Pinching Parameters")
    print("=" * 60)
    
    bolt_params = calculate_bolt_pinching_params(
        d_bolt=16.0,
        t_plate=10.0,
        fy_bolt=640.0
    )
    
    print(f"Bolt M16, fy=640 MPa")
    print(f"Gap clearance: {bolt_params['gap_clearance']:.2f} mm")
    print(f"Yield force: {bolt_params['Vy']:.0f} N")
    print(f"Ultimate force: {bolt_params['Vu']:.0f} N")
    print()
    
    tcl_code = generate_pinching4_tcl(5001, bolt_params)
    print("Generated TCL code:")
    print(tcl_code)
    
    # Test material conversion
    print("=" * 60)
    print("Testing Material Value Conversion")
    print("=" * 60)
    
    fc_nominal = 30.0
    fc_expected = convert_material_strength(fc_nominal, "concrete", "nominal", "expected")
    print(f"Concrete: {fc_nominal} MPa (nominal) → {fc_expected:.1f} MPa (expected)")
    
    fy_nominal = 500.0
    fy_expected = convert_material_strength(fy_nominal, "rebar", "nominal", "expected")
    print(f"Rebar: {fy_nominal} MPa (nominal) → {fy_expected:.1f} MPa (expected)")
    print()
    
    # Test effective width
    print("=" * 60)
    print("Testing Effective Width (Shear Lag)")
    print("=" * 60)
    
    bp = 270.0
    Le = 3000.0
    
    beff_mid = effective_width_ec4(bp, Le, "midspan")
    beff_sup = effective_width_ec4(bp, Le, "support")
    
    print(f"Plate width bp = {bp} mm, Le = {Le} mm")
    print(f"Effective width at midspan: {beff_mid:.1f} mm ({beff_mid/bp*100:.1f}%)")
    print(f"Effective width at support: {beff_sup:.1f} mm ({beff_sup/bp*100:.1f}%)")
    print()
    
    # Test plastic hinge length
    print("=" * 60)
    print("Testing Plastic Hinge Length")
    print("=" * 60)
    
    L = 1500.0
    h = 500.0
    db = 20.0
    fy = 500.0
    
    Lp_priestley = plastic_hinge_length_priestley(L, h, db, fy)
    Lp_paulay = plastic_hinge_length_paulay(L, h)
    
    print(f"L = {L} mm, h = {h} mm, db = {db} mm, fy = {fy} MPa")
    print(f"Lp (Priestley): {Lp_priestley:.1f} mm")
    print(f"Lp (Paulay): {Lp_paulay:.1f} mm")
    print()
    
    print("=" * 60)
    print("All tests completed!")
    print("=" * 60)
