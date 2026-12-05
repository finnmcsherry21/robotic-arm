"""FM-6 CP5 finite-element engine (gmsh tet mesh + scikit-fem quadratic tets, pyamg solver).

Printed parts are modelled as a transversely isotropic solid whose weak axis is the PRINT Z axis (layer normal), taken
from the part's print orientation in print/print_table.json. Elements within the shell thickness of the surface use the
printed-wall modulus; deeper elements use the infill modulus (gyroid, relative stiffness ASSUMED below). Steel parts
pressed into a printed part (pins, axle cores) can be meshed as steel inclusions.

Strength check (per element, in the print frame):
    in-plane: von Mises / X_t (along-layer tensile strength)
    layers:   sqrt( (max(s_zz, 0) / Z_t)^2 + (t_xz^2 + t_yz^2) / S_z^2 )   (across-layer tension + interlayer shear)
    SF = 1 / max(index). Elements within EXCL mm of a fixed patch are left out of the reported SF (support singularity);
    the raw maximum is also reported.
Materials: Bambu PLA Basic / PETG Basic TDS v3 (tensile XY / Z, bending modulus XY), see the DFP skill table T1.
"""
import math, json, os, time
import numpy as np
import gmsh
import skfem
from skfem import MeshTet, ElementTetP2, ElementVector, Basis, FacetBasis, asm, BilinearForm, LinearForm, Functional, condense
from skfem.helpers import sym_grad, dot
import scipy.sparse as sp
import scipy.sparse.linalg as spla
import pyamg

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))

# ------------------------------------------------------------------ materials (MPa, mm)
MAT = {
    # E_xy: Bambu bending modulus XY; E_z ASSUMED 0.9 E_xy. X_t / Z_t: Bambu tensile XY / Z. S_z (interlayer shear) ASSUMED 0.6 Z_t.
    "PLA":  dict(E_xy=2750.0, E_z=2475.0, nu=0.33, X_t=35.0, Z_t=31.0, S_z=18.6, rho=1.24e-9),
    "PETG": dict(E_xy=1950.0, E_z=1755.0, nu=0.35, X_t=51.0, Z_t=35.0, S_z=21.0, rho=1.27e-9),
    "steel": dict(E=200000.0, nu=0.29, Y=600.0),
}
PROFILE = {   # print/bambu presets: (shell thickness mm, infill relative stiffness ASSUMED for gyroid at that density)
    "STRONG": (1.6, 0.25), "SOLID": (1.6, 1.0), "GEAR": (1.2, 1.0), "STD": (1.6, 0.10), "PULLEY": (1.2, 0.25),
}
ORIENT = {"as-is": (None, 0), "flip": ("x", 180), "x+90": ("x", 90), "x-90": ("x", -90), "y+90": ("y", 90), "y-90": ("y", -90)}
EXCL = 1.5

def rotm(axis, ang):
    if axis is None: return np.eye(3)
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    if axis == "x": return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

def c_transiso(E_p, E_z, nu_p, nu_zp=None, G_zp=None):
    """4th-order stiffness, isotropic in x-y, axis z."""
    nu_zp = nu_p if nu_zp is None else nu_zp
    nu_pz = nu_zp * E_p / E_z          # Poisson ratio: strain in z from stress in-plane... use symmetric compliance
    G_p = E_p / (2 * (1 + nu_p)); G_zp = G_zp or E_z / (2 * (1 + nu_zp))
    S = np.zeros((6, 6))
    S[0, 0] = S[1, 1] = 1 / E_p; S[2, 2] = 1 / E_z
    S[0, 1] = S[1, 0] = -nu_p / E_p
    S[0, 2] = S[2, 0] = S[1, 2] = S[2, 1] = -nu_zp / E_z
    S[3, 3] = S[4, 4] = 1 / G_zp; S[5, 5] = 1 / G_p        # Voigt order xx yy zz yz xz xy (engineering shear)
    Cv = np.linalg.inv(S)
    vo = {(0, 0): 0, (1, 1): 1, (2, 2): 2, (1, 2): 3, (2, 1): 3, (0, 2): 4, (2, 0): 4, (0, 1): 5, (1, 0): 5}
    C = np.zeros((3, 3, 3, 3))
    for i in range(3):
        for j in range(3):
            for k in range(3):
                for l in range(3):
                    C[i, j, k, l] = Cv[vo[(i, j)], vo[(k, l)]]
    return C

def c_iso(E, nu):
    return c_transiso(E, E, nu)

def rotate_C(C, Q):
    return np.einsum("ia,jb,kc,ld,abcd->ijkl", Q, Q, Q, Q, C, optimize=True)

# ------------------------------------------------------------------ meshing
def mesh_step(path, h, hmin=None, curv=10, extra=None, refine=None):
    """Tet mesh of a STEP file (mm). extra: list of (x,y,z,r,length,axis) steel cylinders fused in (pressed pins).
    refine: list of (point, radius, size) local refinement balls. Returns MeshTet and per-element steel flag."""
    gmsh.initialize(["-nt", "1"]) if not gmsh.isInitialized() else None
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.clear(); gmsh.model.add("p")
    ents = gmsh.model.occ.importShapes(path)
    vols = [e for e in ents if e[0] == 3]
    steel_tags = []
    if extra:
        for (x, y, z, r, ln, ax) in extra:
            d = {"x": (ln, 0, 0), "y": (0, ln, 0), "z": (0, 0, ln)}[ax]
            steel_tags.append(gmsh.model.occ.addCylinder(x, y, z, *d, r))
        out, omap = gmsh.model.occ.fragment(vols, [(3, t) for t in steel_tags])
        gmsh.model.occ.synchronize()
        steel_new = set()
        for k, t in enumerate(steel_tags):
            for e in omap[len(vols) + k]: steel_new.add(e[1])
    else:
        gmsh.model.occ.synchronize(); steel_new = set()
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", hmin or h / 4)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", curv)
    gmsh.option.setNumber("Mesh.Algorithm3D", 10)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    if refine:
        fl = []
        for (p, r, s) in refine:
            f = gmsh.model.mesh.field.add("Ball")
            gmsh.model.mesh.field.setNumber(f, "XCenter", p[0]); gmsh.model.mesh.field.setNumber(f, "YCenter", p[1]); gmsh.model.mesh.field.setNumber(f, "ZCenter", p[2])
            gmsh.model.mesh.field.setNumber(f, "Radius", r); gmsh.model.mesh.field.setNumber(f, "VIn", s); gmsh.model.mesh.field.setNumber(f, "VOut", h)
            fl.append(f)
        fm = gmsh.model.mesh.field.add("Min"); gmsh.model.mesh.field.setNumbers(fm, "FieldsList", fl)
        gmsh.model.mesh.field.setAsBackgroundMesh(fm)
    gmsh.model.mesh.generate(3)
    nt, nc, _ = gmsh.model.mesh.getNodes()
    P = nc.reshape(-1, 3)
    idx = {t: i for i, t in enumerate(nt)}
    T, steel = [], []
    for (dim, tag) in gmsh.model.getEntities(3):
        et, etags, en = gmsh.model.mesh.getElements(dim, tag)
        for t_, e_ in zip(et, en):
            if t_ != 4: continue
            con = np.vectorize(idx.get)(e_.reshape(-1, 4))
            T.append(con); steel.append(np.full(len(con), tag in steel_new))
    T = np.vstack(T); steel = np.concatenate(steel)
    used = np.unique(T); remap = -np.ones(len(P), int); remap[used] = np.arange(len(used))
    m = MeshTet(P[used].T.copy(), remap[T].T.copy())
    return m, steel

# ------------------------------------------------------------------ model
class Model:
    def __init__(self, mesh, material="PLA", profile="STRONG", orient="as-is", steel=None, name=""):
        self.m, self.name = mesh, name
        self.mat, self.profile, self.orient = material, profile, orient
        self.e = ElementVector(ElementTetP2())
        self.ib = Basis(self.m, self.e, intorder=2)
        ax, ang = ORIENT[orient]
        self.R = rotm(ax, ang)            # part -> print frame
        Q = self.R.T                      # print -> part frame
        mp = MAT[material]
        self.Cp = rotate_C(c_transiso(mp["E_xy"], mp["E_z"], mp["nu"]), Q)
        self.Cs = c_iso(MAT["steel"]["E"], MAT["steel"]["nu"])
        nel = self.m.t.shape[1]
        self.steel = np.zeros(nel, bool) if steel is None else steel
        shell, rel = PROFILE[profile]
        # distance of each element centroid to the surface (boundary nodes, KD tree)
        from scipy.spatial import cKDTree
        bf = self.m.boundary_facets(); bn = np.unique(self.m.facets[:, bf])
        cen = self.m.p[:, self.m.t].mean(axis=1).T
        # densify the surface samples with facet centroids
        fc = self.m.p[:, self.m.facets[:, bf]].mean(axis=1).T
        d, _ = cKDTree(np.vstack([self.m.p[:, bn].T, fc])).query(cen)
        self.depth = d
        self.sfac = np.where(d <= shell, 1.0, rel)
        self.sfac[self.steel] = 0.0
        self.mfac = self.steel.astype(float)
        self.loads = []; self.fixed_facets = []; self.F = None
        self.f = np.zeros(self.ib.N)

    def _fields(self, basis):
        b0 = basis.with_element(skfem.ElementTetP0())
        return b0.interpolate(self.sfac), b0.interpolate(self.mfac)

    def stress(self, eps, s, mf):
        return np.einsum("ijkl,kl...->ij...", self.Cp, eps) * s + np.einsum("ijkl,kl...->ij...", self.Cs, eps) * mf

    def stiffness(self):
        Cp, Cs = self.Cp, self.Cs
        @BilinearForm
        def a(u, v, w):
            eu = sym_grad(u)
            sig = np.einsum("ijkl,kl...->ij...", Cp, eu) * w.s + np.einsum("ijkl,kl...->ij...", Cs, eu) * w.mf
            return np.einsum("ij...,ij...->...", sig, sym_grad(v))
        s, mf = self._fields(self.ib)
        return asm(a, self.ib, s=s, mf=mf)

    # ---- selections
    def facets(self, pred):
        """Boundary facets whose centroid satisfies pred(x, y, z) (arrays)."""
        bf = self.m.boundary_facets()
        c = self.m.p[:, self.m.facets[:, bf]].mean(axis=1)
        return bf[pred(*c)]

    def fix(self, facets, comps=(0, 1, 2)):
        self.fixed_facets.append((facets, comps))

    def _fb(self, facets):
        return FacetBasis(self.m, self.e, facets=facets, intorder=3)

    def add_wrench(self, facets, F, M=(0, 0, 0), about=None):
        """Distributed traction t(x) = a + b x (x - c) on the facets: resultant force F and moment M (about 'about', default
        the patch centroid). Rigid-like coupling (RBE3 style) without adding stiffness."""
        fb = self._fb(facets)
        A = asm(Functional(lambda w: 1.0 + 0 * w.x[0]), fb)
        cx = np.array([asm(Functional(lambda w, i=i: w.x[i]), fb) for i in range(3)]) / A
        J = np.zeros((3, 3))
        for i in range(3):
            for j in range(3):
                J[i, j] = asm(Functional(lambda w, i=i, j=j: (w.x[i] - cx[i]) * (w.x[j] - cx[j])), fb)
        Jp = np.trace(J) * np.eye(3) - J                 # polar inertia tensor of the patch
        F = np.asarray(F, float); M = np.asarray(M, float)
        if about is not None:                            # move the moment to the patch centroid
            M = M + np.cross(np.asarray(about, float) - cx, F)
        a = F / A; b = np.linalg.solve(Jp, M)
        @LinearForm
        def l(v, w):
            r = [w.x[i] - cx[i] for i in range(3)]
            t = [a[0] + b[1] * r[2] - b[2] * r[1], a[1] + b[2] * r[0] - b[0] * r[2], a[2] + b[0] * r[1] - b[1] * r[0]]
            return t[0] * v[0] + t[1] * v[1] + t[2] * v[2]
        self.f += asm(l, fb)
        self.loads.append(dict(kind="wrench", n=len(facets), F=F.tolist(), M=M.tolist(), area=A, centroid=cx.tolist()))
        return cx

    def add_bearing(self, facets, F, axis, center):
        """Radial load F (vector) pushed into a bore or onto a pin surface: pressure p0 max(0, cos) on the half facing the load,
        acting along the facet normal, scaled so that the resultant equals F. axis: bore axis; the axial part of F is dropped."""
        fb = self._fb(facets)
        F = np.asarray(F, float); ax = np.asarray(axis, float) / np.linalg.norm(axis)
        Fr = F - ax * F.dot(ax); fh = Fr / np.linalg.norm(Fr)
        def tr(w):
            n = w.n
            # surface where the load presses: the material on the far side of the gap; the traction on the part is along -n
            # where -n points along the load (bore: load pushes outward on the side the load points to)
            c = -(n[0] * fh[0] + n[1] * fh[1] + n[2] * fh[2])
            c = np.maximum(c, 0)
            return [-n[i] * c for i in range(3)]
        R = np.array([asm(Functional(lambda w, i=i: tr(w)[i]), fb) for i in range(3)])
        p0 = np.linalg.norm(Fr) / max(R.dot(fh), 1e-12)
        @LinearForm
        def l(v, w):
            t = tr(w)
            return p0 * (t[0] * v[0] + t[1] * v[1] + t[2] * v[2])
        self.f += asm(l, fb)
        self.loads.append(dict(kind="bearing", n=len(facets), F=Fr.tolist(), p0=p0, resultant=(p0 * R).tolist()))

    def add_pressure_patch(self, facets, F):
        """Uniform traction F/A on a patch (e.g. a tooth or lobe contact strip)."""
        return self.add_wrench(facets, F, (0, 0, 0))

    # ---- solve
    def reset_loads(self):
        self.f = np.zeros(self.ib.N); self.loads = []

    def solve(self, tol=1e-8, maxiter=3000):
        t0 = time.time()
        if getattr(self, "_cache", None) is not None and self._cache[0] == len(self.fixed_facets):
            _, D, I, ml, K = self._cache
            b = (self.f - K @ np.zeros(self.ib.N))[I]
            res = []
            xi = ml.solve(b, tol=tol, accel="cg", maxiter=maxiter, residuals=res)
            x = np.zeros(self.ib.N); x[I] = xi; self.u = x
            self.solve_info = dict(ndof=int(self.ib.N), nel=int(self.m.t.shape[1]), iters=len(res), relres=float(res[-1] / res[0]) if res else 0.0,
                                   seconds=time.time() - t0)
            return x
        K = self.stiffness()
        D = []
        for (fac, comps) in self.fixed_facets:
            dofs = self.ib.get_dofs(facets=fac)
            names = {0: "u^1", 1: "u^2", 2: "u^3"}
            for c in comps:
                D.append(dofs.all([names[c]]))
        D = np.unique(np.concatenate(D))
        A, b, x, I = condense(K, self.f, D=D)
        # rigid body modes as near-null space
        X = self.ib.doflocs
        ndof = self.ib.N
        B = np.zeros((ndof, 6))
        comp = np.arange(ndof) % 3   # skfem ElementVector dof ordering: interleaved per node? check via nodal_dofs
        B = rbm(self.ib)
        ml = pyamg.smoothed_aggregation_solver(A.tocsr(), B=B[I], max_coarse=500)
        res = []
        xi = ml.solve(b, tol=tol, accel="cg", maxiter=maxiter, residuals=res)
        x = np.zeros(ndof); x[I] = xi
        self.u = x
        self._cache = (len(self.fixed_facets), D, I, ml, K)
        self.solve_info = dict(ndof=int(ndof), nel=int(self.m.t.shape[1]), iters=len(res), relres=float(res[-1] / res[0]) if res else 0.0,
                               seconds=time.time() - t0)
        return x

    # ---- post
    def results(self):
        ib = self.ib
        uu = ib.interpolate(self.u)
        eps = sym_grad(uu)
        s, mf = self._fields(ib)
        sig = np.einsum("ijkl,kl...->ij...", self.Cp, eps) * s + np.einsum("ijkl,kl...->ij...", self.Cs, eps) * mf
        Rm = self.R
        sp_ = np.einsum("ai,ij...,bj->ab...", Rm, sig, Rm)          # print frame
        mp = MAT[self.mat]
        vm = np.sqrt(0.5 * ((sp_[0, 0] - sp_[1, 1]) ** 2 + (sp_[1, 1] - sp_[2, 2]) ** 2 + (sp_[2, 2] - sp_[0, 0]) ** 2)
                     + 3 * (sp_[0, 1] ** 2 + sp_[1, 2] ** 2 + sp_[0, 2] ** 2))
        lay = np.sqrt((np.maximum(sp_[2, 2], 0) / mp["Z_t"]) ** 2 + (sp_[0, 2] ** 2 + sp_[1, 2] ** 2) / mp["S_z"] ** 2)
        # infill elements: gyroid strength taken proportional to its relative stiffness (ASSUMED), so the index uses the
        # stress divided by the relative stiffness (= the strain-based stress of solid material)
        kf = np.where(self.sfac > 0, 1.0 / np.maximum(self.sfac, 1e-9), 0.0)[:, None]
        vm_s = vm; vm = vm * kf; lay = lay * kf
        fi_ip = vm / mp["X_t"]
        steel = self.steel
        vm_true_e = vm_s.max(axis=1)
        vm_e = vm.max(axis=1); fi_e = np.maximum(fi_ip, lay).max(axis=1); lay_e = lay.max(axis=1)
        szz_e = sp_[2, 2].max(axis=1)
        printed = ~steel
        # exclusion zone near fixed patches
        cen = self.m.p[:, self.m.t].mean(axis=1).T
        from scipy.spatial import cKDTree
        fx = np.concatenate([f for f, _ in self.fixed_facets]) if self.fixed_facets else np.array([], int)
        if len(fx):
            fpts = self.m.p[:, self.m.facets[:, fx]].reshape(3, -1).T
            dfix, _ = cKDTree(fpts).query(cen)
        else:
            dfix = np.full(len(cen), 1e9)
        ok = printed & (dfix > EXCL)
        i_max = np.where(ok)[0][np.argmax(fi_e[ok])] if ok.any() else 0
        out = dict(part=self.name, material=self.mat, profile=self.profile, orient=self.orient, **self.solve_info,
                   max_disp_mm=float(np.abs(self.u).reshape(-1)[:].max()),
                   vm_max_MPa=float(vm_e[ok].max()), vm_p99_MPa=float(np.percentile(vm_e[ok], 99.5)),
                   fi_max=float(fi_e[ok].max()), fi_raw_max=float(fi_e[printed].max()),
                   layer_index_max=float(lay_e[ok].max()), szz_max_MPa=float(szz_e[ok].max()),
                   SF=float(1 / max(fi_e[ok].max(), 1e-9)), SF_raw=float(1 / max(fi_e[printed].max(), 1e-9)),
                   SF_mode=("layers" if lay_e[i_max] >= vm_e[i_max] / mp["X_t"] else "in-plane"),
                   at_mm=[round(float(v), 1) for v in cen[i_max]])
        out["vm_true_max_MPa"] = float(vm_true_e[ok].max())
        if steel.any():
            out["steel_vm_max_MPa"] = float(vm_true_e[steel].max())
        self.vm_e, self.fi_e = vm_e, fi_e
        return out

    def disp_at(self, pts):
        """Displacement at points (3, n) by probing the P2 field."""
        pts = np.asarray(pts, float).reshape(3, -1)
        P = self.ib.probes(pts)
        return (P @ self.u).reshape(3, -1) if False else np.vstack([self.ib.probes(pts) @ self.u]).reshape(-1)

    def rigid_fit(self, facets):
        """Mean translation and small rotation of a facet patch (least squares on its nodes)."""
        nodes = np.unique(self.m.facets[:, facets])
        X = self.m.p[:, nodes].T
        nd = self.ib.nodal_dofs[:, nodes]                  # (3, n)
        U = self.u[nd].T
        c = X.mean(axis=0); r = X - c
        # U = t + w x r  -> solve least squares
        A = np.zeros((3 * len(r), 6)); bb = U.reshape(-1)
        for k, rk in enumerate(r):
            A[3 * k:3 * k + 3, :3] = np.eye(3)
            A[3 * k:3 * k + 3, 3:] = -np.array([[0, -rk[2], rk[1]], [rk[2], 0, -rk[0]], [-rk[1], rk[0], 0]])
        sol, *_ = np.linalg.lstsq(A, bb, rcond=None)
        return dict(center=c, t=sol[:3], w=sol[3:])

def rbm(ib):
    """6 rigid-body modes on the vector P2 basis (dof locations)."""
    X = ib.doflocs                      # (3, N): location of each dof
    N = ib.N
    B = np.zeros((N, 6))
    # component of each dof
    comp = np.zeros(N, int)
    for c, name in enumerate(("u^1", "u^2", "u^3")):
        idx = ib.get_dofs().all(name) if hasattr(ib.get_dofs(), "all") else None
    # skfem: ElementVector interleaves components: dof k has component k % 3 for nodal and facet/edge dofs alike
    comp = np.arange(N) % 3
    x, y, z = X
    for c in range(3):
        B[comp == c, c] = 1.0
    # rotations: about x: (0, -z, y); about y: (z, 0, -x); about z: (-y, x, 0)
    B[comp == 1, 3] = -z[comp == 1]; B[comp == 2, 3] = y[comp == 2]
    B[comp == 0, 4] = z[comp == 0]; B[comp == 2, 4] = -x[comp == 2]
    B[comp == 0, 5] = -y[comp == 0]; B[comp == 1, 5] = x[comp == 1]
    return B
