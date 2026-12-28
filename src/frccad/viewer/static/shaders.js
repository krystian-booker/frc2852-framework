// Two small materials draw everything: shaded faces and constant-width edge lines.
// Both are instanced, with a colour per part, so a thousand identical bolts are one draw call.

import {
  DoubleSide, IncrementWrapStencilOp, LessEqualStencilFunc, MeshBasicMaterial, ShaderMaterial, Vector2, Vector4,
} from "three";

const FACE_VERTEX = `
attribute vec4 tint;      // colour and opacity of this part, linear
attribute float slant;    // which way this part's section hatching leans
varying vec4 vTint;
varying float vSlant;
varying vec3 vNormalView;
varying vec3 vWorld;
void main() {
  vec4 world = instanceMatrix * vec4(position, 1.0);
  vWorld = world.xyz;
  vTint = tint;
  vSlant = slant;
  vNormalView = mat3(viewMatrix) * mat3(instanceMatrix) * normal;
  gl_Position = projectionMatrix * viewMatrix * world;
}`;

// Light comes from over the viewer's left shoulder, so every view is lit the same way and nothing is black.
// CAP is the variant for section faces: flat and hatched, with the hatching fixed to the screen.
const FACE_FRAGMENT = `
uniform float flatness;
uniform float ratio;
uniform vec4 cut;
varying vec4 vTint;
varying float vSlant;
varying vec3 vNormalView;
varying vec3 vWorld;
void main() {
  #ifdef CUT
    if (dot(cut.xyz, vWorld) + cut.w > 0.0) discard;
  #endif
  vec3 color = vTint.rgb;
  #ifdef CAP
    float stripe = fract((gl_FragCoord.x + vSlant * gl_FragCoord.y) / (9.0 * ratio));
    vec3 lit = mix(color, vec3(1.0), 0.2) * (stripe < 0.2 ? 0.45 : 1.0);
  #else
  vec3 n = normalize(vNormalView);
  if (!gl_FrontFacing) n = -n;
  float light = 0.42 + 0.50 * max(dot(n, normalize(vec3(-0.35, 0.55, 0.76))), 0.0) + 0.16 * max(n.z, 0.0);
  float shine = 0.10 * pow(max(dot(n, normalize(vec3(-0.18, 0.29, 0.94))), 0.0), 40.0);
  vec3 lit = mix(color * light + shine, color, flatness);
  #endif
  gl_FragColor = vec4(lit, vTint.a);
  #include <colorspace_fragment>
}`;

const LINE_VERTEX = `
attribute vec3 from;
attribute vec3 to;
attribute vec3 sideA;     // normals of the two facets that meet here; zero for a real edge
attribute vec3 sideB;
attribute vec2 corner;    // x: which end, y: which side
attribute vec4 tint;
uniform vec2 pixels;      // drawing size
uniform float width;      // in pixels
uniform float fineness;   // below 1 when parts look small, so that edges do not turn into a black mass
uniform vec3 eye;
uniform vec3 gaze;
varying vec4 vTint;
varying vec3 vWorld;
void main() {
  vec4 worldA = instanceMatrix * vec4(from, 1.0);
  vec4 worldB = instanceMatrix * vec4(to, 1.0);
  vWorld = mix(worldA.xyz, worldB.xyz, corner.x);
  vTint = tint;
  // On a curved surface, draw only the outline: where one facet faces the viewer and the next faces away.
  vec3 ray = isOrthographic ? gaze : normalize(worldA.xyz - eye);
  mat3 turn = mat3(instanceMatrix);
  bool towardA = dot(turn * sideA, ray) < -1e-4; // edge-on counts as away, so a rounded plate gets its end line
  bool towardB = dot(turn * sideB, ray) < -1e-4;
  if (dot(sideA, sideA) > 0.0 && towardA == towardB) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }
  vec4 a = projectionMatrix * viewMatrix * worldA;
  vec4 b = projectionMatrix * viewMatrix * worldB;
  vec2 along = (b.xy / b.w - a.xy / a.w) * pixels;
  float size = length(along);
  along = size > 1e-4 ? along / size : vec2(1.0, 0.0);
  vec4 here = corner.x < 0.5 ? a : b;
  vec2 shift = (vec2(-along.y, along.x) * corner.y + along * (corner.x * 2.0 - 1.0) * 0.5) * width * fineness;
  here.xy += shift / pixels * here.w;
  gl_Position = here;
}`;

const LINE_FRAGMENT = `
uniform vec4 cut;
varying vec4 vTint;
varying vec3 vWorld;
void main() {
  #ifdef CUT
    if (dot(cut.xyz, vWorld) + cut.w > 0.01) discard;
  #endif
  gl_FragColor = vTint;
  #include <colorspace_fragment>
}`;

/** `shared` holds the uniforms that every material reads, so the stage sets each one once per frame. */
export function sharedUniforms() {
  return {
    flatness: { value: 0 },
    ratio: { value: 1 },
    fineness: { value: 1 },
    cut: { value: new Vector4() },
    eye: { value: null },
    gaze: { value: null },
    pixels: { value: new Vector2(1, 1) },
  };
}

export function faceMaterial(shared, { transparent = false } = {}) {
  return new ShaderMaterial({
    uniforms: shared,
    vertexShader: FACE_VERTEX,
    fragmentShader: FACE_FRAGMENT,
    side: DoubleSide, // so that open vendor meshes, and tubes cut open, show their insides
    transparent,
    depthWrite: !transparent,
    forceSinglePass: true,
    polygonOffset: true, // edges sit exactly on faces, so faces step back a little
    polygonOffsetFactor: 1.5,
    polygonOffsetUnits: 2,
  });
}

/** Section faces. Each one counts in the stencil buffer, so places cut through twice can be found. */
export function capMaterial(shared) {
  return new ShaderMaterial({
    uniforms: shared,
    vertexShader: FACE_VERTEX,
    fragmentShader: FACE_FRAGMENT,
    defines: { CAP: 1 },
    side: DoubleSide,
    transparent: true,
    stencilWrite: true,
    stencilZPass: IncrementWrapStencilOp,
    stencilZFail: IncrementWrapStencilOp,
  });
}

/** Paints the section plane wherever two or more parts are cut in the same place: a real overlap. */
export function overlapMaterial(color) {
  return new MeshBasicMaterial({
    color,
    side: DoubleSide,
    transparent: true,
    stencilWrite: true,
    stencilFunc: LessEqualStencilFunc, // passes where 2 <= count
    stencilRef: 2,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -2,
  });
}

export function lineMaterial(shared, width, { depthTest = true } = {}) {
  return new ShaderMaterial({
    uniforms: { ...shared, width: { value: width } },
    vertexShader: LINE_VERTEX,
    fragmentShader: LINE_FRAGMENT,
    side: DoubleSide,
    transparent: true,
    depthTest,
  });
}
