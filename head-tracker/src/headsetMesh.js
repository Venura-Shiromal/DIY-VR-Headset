import * as THREE from "three";

const shellMaterial = new THREE.MeshStandardMaterial({
  color: 0x252e3b,
  metalness: 0.25,
  roughness: 0.48,
});
const trimMaterial = new THREE.MeshStandardMaterial({
  color: 0x536174,
  metalness: 0.5,
  roughness: 0.32,
});
const lensMaterial = new THREE.MeshPhysicalMaterial({
  color: 0x64ced5,
  metalness: 0.24,
  roughness: 0.13,
  transparent: true,
  opacity: 0.8,
  clearcoat: 0.9,
});
const detailMaterial = new THREE.MeshStandardMaterial({
  color: 0x101720,
  metalness: 0.12,
  roughness: 0.38,
});

function addBox(parent, material, size, position, radius = 0) {
  const geometry = new THREE.BoxGeometry(size[0], size[1], size[2]);
  const mesh = new THREE.Mesh(geometry, material);
  mesh.position.set(position[0], position[1], position[2]);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  parent.add(mesh);

  if (radius > 0) {
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(geometry),
      new THREE.LineBasicMaterial({ color: 0x6a7c92, transparent: true, opacity: 0.48 }),
    );
    edges.position.copy(mesh.position);
    parent.add(edges);
  }
  return mesh;
}

export function createHeadsetMesh() {
  const headset = new THREE.Group();
  headset.name = "Manual headset";

  addBox(headset, shellMaterial, [1.32, 0.58, 0.3], [0, 0, 0]);
  addBox(headset, trimMaterial, [1.19, 0.47, 0.035], [0, 0, -0.168]);
  addBox(headset, detailMaterial, [0.26, 0.13, 0.025], [0, 0.345, -0.02]);
  addBox(headset, trimMaterial, [0.09, 0.035, 0.027], [0, 0.345, -0.04]);

  for (const x of [-0.31, 0.31]) {
    const ring = new THREE.Mesh(
      new THREE.TorusGeometry(0.19, 0.025, 12, 48),
      trimMaterial,
    );
    ring.position.set(x, 0, -0.196);
    headset.add(ring);

    const lens = new THREE.Mesh(
      new THREE.CircleGeometry(0.155, 40),
      lensMaterial,
    );
    lens.position.set(x, 0, -0.194);
    headset.add(lens);

    const innerRing = new THREE.Mesh(
      new THREE.TorusGeometry(0.12, 0.008, 8, 40),
      new THREE.MeshBasicMaterial({ color: 0xa2f4ef }),
    );
    innerRing.position.set(x, 0, -0.201);
    headset.add(innerRing);
  }

  const strapPoints = [
    new THREE.Vector3(-0.57, 0.16, 0.1),
    new THREE.Vector3(-0.75, 0.13, 0.28),
    new THREE.Vector3(-0.78, 0, 0.34),
    new THREE.Vector3(-0.75, -0.13, 0.28),
    new THREE.Vector3(-0.57, -0.16, 0.1),
  ];
  const strapCurve = new THREE.CatmullRomCurve3(strapPoints);
  const strap = new THREE.Mesh(
    new THREE.TubeGeometry(strapCurve, 36, 0.045, 8, false),
    shellMaterial,
  );
  headset.add(strap);

  const oppositeStrap = strap.clone();
  oppositeStrap.scale.x = -1;
  headset.add(oppositeStrap);

  return headset;
}
