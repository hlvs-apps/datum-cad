// datum frozen body "frozen_cyl": 3 faces, 3 edges, 2 vertices (exact B-rep, describe_brep)
function datumFrozen_frozen_cyl(root: DatumFrozenComponent): DatumFrozenBRepBody {
  return datumFrozenBody(root, "frozen_cyl", [
    2, 2.5, 1, 0, 2.5, 1, 0.5, 2, 0, 0, 2, 2.2, 1, 0, 0, 0,
    1, 0.3, 1, 1, 2, 2.2, 1, 0.5, 0, 0, 1, 0.3, 1, 1, 3, 0,
    1, 2.2, 1, 0, 0, 0, -1, 1, 1, 0, 1, 0, 1, 2.2, 1, 0.5,
    0, 0, 1, 1, 1, 1, 0, 0, 2, 2.2, 1, 0, 0, 0, 1, 0.3,
    2, 1, 1, 1, 1, 0, 0,
  ]);
}
