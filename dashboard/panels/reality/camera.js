// Rides along with the robot, but doesn't turn with it. The D-pad moves it
// (/station/view), and so does the mouse: drag orbits, right drag pans, the wheel
// zooms. The same as in LunaSIM.

import * as THREE from '../../vendor/three/three.module.js';

const LOWEST_RAD = 0.035;
const STRAIGHT_DOWN_RAD = Math.PI / 2;
const CLOSEST_M = 0.4;
const FARTHEST_M = 14;
const ORBIT_RAD_PER_S = 1.75;
const ZOOM_PER_S = 0.3; // what is left of the distance after a second
const PAN_M_PER_S = 2;
const DRAG_RAD_PER_PIXEL = 0.007;
const ABOVE_TRACKS = new THREE.Vector3(0, 0, 0.22);

const clamp = (value, low, high) => Math.min(high, Math.max(low, value));
const wrapAngle = (angle) => Math.atan2(Math.sin(angle), Math.cos(angle));

function lookingAlong(yaw, elevation) {
    const level = Math.cos(elevation);
    return new THREE.Vector3(
        Math.cos(yaw) * level,
        Math.sin(yaw) * level,
        -Math.sin(elevation),
    );
}

export const VIEWS = ['Behind the robot', 'From above', 'The whole arena'];

export class ChaseCamera {
    // arena: [x0, y0, x1, y1], known to be right only once the robot is aligned
    constructor(camera, element, arena) {
        this.camera = camera;
        this.arena = arena;
        this.isInArena = false;
        this.robot = new THREE.Vector3();
        this.heading = 0;
        this.view = 0;
        this.isPlaced = false;
        this.choose(0);
        this.hearMouse(element);
    }

    hearMouse(element) {
        element.addEventListener('contextmenu', (e) => e.preventDefault());
        element.addEventListener('pointerdown', (e) =>
            element.setPointerCapture(e.pointerId),
        );
        element.addEventListener('pointermove', (e) => {
            if (e.buttons & 1) this.orbit(e.movementX, e.movementY);
            else if (e.buttons)
                this.pan(
                    (e.movementX * this.goal.distance) / element.clientHeight,
                    (e.movementY * this.goal.distance) / element.clientHeight,
                );
        });
        element.addEventListener(
            'wheel',
            (e) => {
                e.preventDefault();
                this.zoom(0.84 ** clamp(-e.deltaY / 100, -3, 3));
            },
            { passive: false },
        );
    }

    // What the operator's controller asks for, over a stretch of time
    obey(view, seconds) {
        this.goal.yaw += view.orbit * ORBIT_RAD_PER_S * seconds;
        this.zoom(ZOOM_PER_S ** (view.zoom * seconds));
        this.pan(
            -view.pan_x * PAN_M_PER_S * seconds,
            view.pan_y * PAN_M_PER_S * seconds,
        );
    }

    choose(view) {
        this.view = (view + VIEWS.length) % VIEWS.length;
        this.isFollowing = this.view < 2;
        this.pivot = ABOVE_TRACKS.clone();

        if (this.view === 0) this.goal = this.behindRobot();
        if (this.view === 1)
            this.goal = {
                yaw: this.heading,
                elevation: STRAIGHT_DOWN_RAD,
                distance: 4.5,
            };
        if (this.view === 2) {
            const [x0, y0, x1, y1] = this.arena;
            this.pivot.set((x0 + x1) / 2, (y0 + y1) / 2, 0);
            const across = Math.max(
                y1 - y0,
                (x1 - x0) / (this.camera.aspect || 1),
            );
            const half = THREE.MathUtils.degToRad(this.camera.fov / 2);
            this.goal = {
                yaw: Math.PI / 2,
                elevation: STRAIGHT_DOWN_RAD,
                distance: (0.56 * across) / Math.tan(half),
            };
        }
    }

    // From a raised angle behind the robot, or from its side if the camera would
    // stand behind the arena's wall
    behindRobot() {
        const distance = 3.4;
        const isInside = (yaw, elevation) => {
            if (!this.isInArena) return true;
            const eye = this.robot
                .clone()
                .add(ABOVE_TRACKS)
                .addScaledVector(lookingAlong(yaw, elevation), -distance);
            const [x0, y0, x1, y1] = this.arena;
            return eye.x > x0 && eye.y > y0 && eye.x < x1 && eye.y < y1;
        };

        for (const aside of [0.35, -0.35, 0.9, -0.9, 1.3, -1.3, 1.7, -1.7])
            for (const elevation of [0.62, 0.8])
                if (isInside(this.heading + aside, elevation))
                    return { yaw: this.heading + aside, elevation, distance };

        return { yaw: this.heading + 0.35, elevation: 1.2, distance };
    }

    orbit(right, down) {
        this.goal.yaw -= right * DRAG_RAD_PER_PIXEL;
        this.goal.elevation = clamp(
            this.goal.elevation + down * DRAG_RAD_PER_PIXEL,
            LOWEST_RAD,
            STRAIGHT_DOWN_RAD,
        );
    }

    zoom(factor) {
        this.goal.distance = clamp(
            this.goal.distance * factor,
            CLOSEST_M,
            FARTHEST_M,
        );
    }

    pan(right, up) {
        if (!right && !up) return;

        if (this.isFollowing) {
            this.pivot.add(this.robot);
            this.isFollowing = false;
        }

        const { yaw } = this.goal;
        this.pivot.x += up * Math.cos(yaw) - right * Math.sin(yaw);
        this.pivot.y += up * Math.sin(yaw) + right * Math.cos(yaw);
    }

    // The frame that everything is drawn in turned: the robot found out where it is
    reframe(turned) {
        this.goal.yaw += turned;
        this.shown = null;
    }

    // heightAt(x, y): of the ground, or NaN
    update(seconds, robot, heading, heightAt) {
        this.heading = heading;

        if (!this.isPlaced) {
            this.robot.copy(robot);
            this.isPlaced = true;
            this.choose(this.view);
        }

        // The odometry shakes a little: don't shake with it
        this.robot.lerp(robot, 1 - Math.exp(-8 * seconds));
        const target = this.pivot.clone();
        if (this.isFollowing) target.add(this.robot);

        this.shown ??= { ...this.goal, target: target.clone() };
        const { shown, goal } = this;
        const share = 1 - Math.exp(-18 * seconds);
        shown.yaw += wrapAngle(goal.yaw - shown.yaw) * share;
        shown.elevation += (goal.elevation - shown.elevation) * share;
        shown.distance *= (goal.distance / shown.distance) ** share;
        shown.target.lerp(target, share);

        this.place(shown, heightAt);
    }

    place({ yaw, elevation, distance, target }, heightAt) {
        const ahead = lookingAlong(yaw, elevation);
        const eye = target.clone().addScaledVector(ahead, -distance);
        const ground = heightAt(eye);
        if (ground === ground) eye.z = Math.max(eye.z, ground + 0.06);

        const back = ahead.clone().negate();
        const right = new THREE.Vector3(Math.sin(yaw), -Math.cos(yaw), 0);
        this.camera.position.copy(eye);
        this.camera.quaternion.setFromRotationMatrix(
            new THREE.Matrix4().makeBasis(
                right,
                back.clone().cross(right),
                back,
            ),
        );
    }
}
