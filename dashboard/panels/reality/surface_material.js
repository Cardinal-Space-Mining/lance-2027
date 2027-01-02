// How the ground looks. Its shape is measured, the grain of the soil is made up.
// Never seen is hatched, and what wasn't seen lately turns cold and dull: a smooth
// picture convinces also where it is wrong.

import * as THREE from '../../vendor/three/three.module.js';
import { ACROSS, PLAN_CELL_M, PLAN_CELLS, SIDE } from './layout.js';

export const LAYERS = ['Plan', 'Plain', 'Steps', 'Age'];

const SHARED = `
precision highp sampler2DArray;
uniform sampler2DArray ground;  // height, when seen, kind
uniform sampler2D plan;         // cost or kind, whether known
uniform mat3 planFromHere;
uniform float cell;
uniform float now;
uniform float top;
uniform int layer;
uniform vec4 arena;             // x0 y0 x1 y1, or nothing but 0
varying vec2 vCell;
varying vec3 vPlace;
varying vec3 vInArena;
varying vec3 vUp;
varying float vOver;

vec4 column(ivec2 at) {
    ivec2 in_store = at & ${SIDE * ACROSS - 1};
    int slot = (in_store.y / ${SIDE}) * ${ACROSS} + in_store.x / ${SIDE};
    return texelFetch(ground, ivec3(in_store & ${SIDE - 1}, slot), 0);
}

// Nothing known there, or on the far side of the arena's walls
bool isHidden(float kind) {
    bool is_outside = arena.z > arena.x && (
        vInArena.x < arena.x || vInArena.y < arena.y ||
        vInArena.x > arena.z || vInArena.y > arena.w);
    return kind < .5 || is_outside;
}
`;

const LIFT = `
ivec2 at = ivec2(position.xy + chunk);
vCell = vec2(at);
vec3 transformed = vec3((vec2(at) + .5) * cell, column(at).r);
vInArena = (modelMatrix * vec4(transformed, 1.)).xyz;
vOver = max(0., vInArena.z - top);
transformed.z -= vOver / modelMatrix[2][2];
vPlace = transformed;
vUp = vec3(
    column(at - ivec2(1, 0)).r - column(at + ivec2(1, 0)).r,
    column(at - ivec2(0, 1)).r - column(at + ivec2(0, 1)).r,
    2. * cell);
`;

const TOOLS = `
float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    f = f * f * (3. - 2. * f);
    const vec2 k = vec2(127.1, 311.7);
    vec4 v = fract(43758.5453 * sin(vec4(
        dot(i, k), dot(i + vec2(1, 0), k), dot(i + vec2(0, 1), k), dot(i + 1., k))));
    return mix(mix(v.x, v.y, f.x), mix(v.z, v.w, f.x), f.y);
}

// How much of a wall it is: nobody measured the ground's height there
float wall() {
    return vOver > 0. ? 1. : smoothstep(.22, .10, normalize(vUp).z) * .85;
}

vec3 stepColour(ivec2 at, vec3 soil) {
    vec4 n = vec4(
        column(at + ivec2(3, 0)).r, column(at - ivec2(3, 0)).r,
        column(at + ivec2(0, 3)).r, column(at - ivec2(0, 3)).r);
    float rise = max(max(n.x, n.y), max(n.z, n.w)) - min(min(n.x, n.y), min(n.z, n.w));
    vec3 tint = mix(vec3(.75, .55, .05), vec3(.8, .07, .04), smoothstep(.05, .14, rise));
    return mix(soil, tint, smoothstep(.03, .06, rise) * .7);
}

vec3 planColour(vec3 soil) {
    vec2 place = (planFromHere * vec3(vPlace.xy, 1.)).xy;
    ivec2 at = ivec2(floor(place / ${PLAN_CELL_M})) & ${PLAN_CELLS - 1};
    vec2 what = texelFetch(plan, at, 0).rg;
    if (what.g < .5) return soil;
    if (what.r > 3.5) return mix(soil, vec3(.85, .62, .05), .6);   // too steep
    if (what.r > 2.5) return mix(soil, vec3(.32, .12, .80), .6);   // a crater
    if (what.r > 1.5) return mix(soil, vec3(.85, .16, .04), .6);   // a rock
    return mix(soil, vec3(.80, .50, .05), .5 * what.r * what.r);
}
`;

const COLOUR = `
ivec2 at = ivec2(floor(vCell + .5));
vec4 here = column(at);
if (isHidden(here.b)) discard;

float grain = noise(vPlace.xy * 140.) * .5 + noise(vPlace.xy * 55.) * .3
    + noise(vPlace.xy * 9.) * .2;
vec3 soil = vec3(.36, .34, .315) * (.78 + .42 * grain);
float age = now - here.g;
vec3 cold = vec3(dot(soil, vec3(.33))) * vec3(.62, .70, .84);
soil = mix(soil, cold, smoothstep(20., 90., age) * .75);
soil = mix(soil, vec3(.13, .14, .16), wall());

if (here.b > 2.5) {
    float stripe = step(.5, fract((vPlace.x + vPlace.y) * 9.));
    soil = mix(vec3(.05, .06, .08), vec3(.10, .12, .155), stripe);
} else if (layer == 0) {
    soil = planColour(soil);
} else if (layer == 2) {
    soil = stepColour(at, soil);
} else if (layer == 3) {
    vec3 tint = mix(vec3(.05, .35, .75), vec3(.09, .10, .13), smoothstep(0., 60., age));
    soil = mix(soil, tint, .75);
}

diffuseColor.rgb = soil;
`;

const NORMAL = `
float bump = noise(vPlace.xy * 120.);
vec2 slope = bump - vec2(
    noise(vPlace.xy * 120. + vec2(.5, 0)), noise(vPlace.xy * 120. + vec2(0, .5)));
vec3 up = normalize(normalize(vUp) + vec3(slope, 0) * .28);
up = normalize(mix(up, vec3(0, 0, 1), wall()));
vec3 normal = normalize(normalMatrix * up);
vec3 nonPerturbedNormal = normal;
`;

// Our lines go into three.js's own shaders, which bring light and shadow
function lifted(material, uniforms, changeFragment) {
    material.onBeforeCompile = (shader) => {
        Object.assign(shader.uniforms, uniforms);
        shader.vertexShader =
            `${SHARED}\nattribute vec2 chunk;\n` +
            shader.vertexShader.replace('#include <begin_vertex>', LIFT);
        shader.fragmentShader =
            `${SHARED}\n${TOOLS}\n` + changeFragment(shader.fragmentShader);
    };
    return material;
}

export function groundMaterials(uniforms) {
    const looks = lifted(
        new THREE.MeshStandardMaterial({ roughness: 1 }),
        uniforms,
        (fragment) =>
            fragment
                .replace(
                    '#include <common>',
                    '#include <common>\nuniform mat3 normalMatrix;',
                )
                .replace('#include <color_fragment>', COLOUR)
                .replace('#include <normal_fragment_begin>', NORMAL),
    );
    const shadow = lifted(
        new THREE.MeshDepthMaterial({ depthPacking: THREE.RGBADepthPacking }),
        uniforms,
        (fragment) =>
            fragment.replace(
                '#include <map_fragment>',
                'if (isHidden(column(ivec2(floor(vCell + .5))).b)) discard;',
            ),
    );
    return { looks, shadow };
}
