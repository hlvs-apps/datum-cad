# Exact joint rounds — golden `datum check` snapshot changes

The joint builders drew their fillets and rounds as POLYGONS: the locked socket's foot, flange
fillet and cup-rim round were a revolved square less a torus built from `circle_profile`
(a 64-gon, so the "torus" was a band of 64 cones — 0.137 mm wide on the Ø18 socket's 1.4 mm
foot), its hook fingers' root rounds a 4-segment polyline, and the tongue snap's hole corners
and arm roots 4-segment polylines too. FEM meshed those facets: at the socket link's coarse
mesh the narrow cone bands became badly shaped tets on the foot, the peak of the convergence
gate (`a_locked_socket_links_joint_tension_fem_is_measured`).

They are now EXACT. A builder-only profile, `Profile::Outline` (straight segments and circular
arcs through a point — no builtin makes it), is lowered by the new
`GeometryBackend::profile_outline` (OCCT: one `GC_MakeArcOfCircle` edge per arc; the default
for a backend without arcs is the outline's deterministic polygon, `geom::outline_polygon`).
A revolved arc is a true toroidal / spherical face, an extruded one a true cylinder.

- **Locked socket (`snap_locked` ball / peg):** the base disc + flange + core + cup is ONE
  revolved outline that holds the foot, the flange fillet, the rim round and the cavity (a
  sphere arc) — the same region as the base polygon ∪ the two fillet solids, less the cavity
  sphere and the rim-round sliver (the old construction), but with no boolean and no tangent
  contact for the kernel. A round that does not fit its corner of the outline (not the case for
  any sized socket today) falls back to the old fillet solid / sphere cut, with the now-exact
  torus. The hook fingers' root round is an exact arc of the finger outline.
- **Tongue snap:** the hole's two top corners and each arm's outer root are exact arcs
  (cylinders once extruded).

Every radius, tangency and dimension is unchanged (`JointDims`, `LockDims`, `TongueDims` are
byte-identical in every dump), so every proof number (envelopes, keep-outs, collar fits,
insertion force) is unchanged; only the receiver's / tongue's IR nodes differ.

| Group | Changed (IR dump only: `profiles` + the feature's `shapes`) |
|---|---|
| `examples` | `stand_in_locked_chain.datum` |
| `positive` | `w5c_ball_locked_chain_joint`, `w5c_snap_peg`, `w5d_tongue_paddle` |
| `negative` | `w5c__e0743_socket_in_a_weaker_material`, `w5c__e0744_collar_printed_too_coarse`, `w5c__w0724_unlocked_collar`, `w5d__e0743_tongue_seat_in_abs` |

Every exit code, stdout and stderr (their byte counts and SHA-256) is byte-identical in all
eight; no other case changes.

Kernel tests: `profiles_booleans::a_builder_outline_revolves_and_extrudes_into_exact_tori_spheres_and_cylinders`,
`joints_locked::the_locked_sockets_rounds_are_exact_toroidal_faces_of_the_analytic_size`
(the old geometry fails it: 16 cone faces on the foot), and
`joints_tongue::the_tongue_snaps_rounds_are_exact_cylinders_of_the_analytic_size`.
