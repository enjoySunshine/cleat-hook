/*
 * Planck.js
 *
 * Copyright (c) Erin Catto, Ali Shakiba
 *
 * This source code is licensed under the MIT license found in the
 * LICENSE file in the root directory of this source tree.
 */

import type { Vec2, Vec2Value } from "../common/Vec2";
import type { Body } from "./Body";
import { TimeStep } from "./Solver";
import { Style } from "../util/Testbed";
import { normalizeLoadLimit, readLoadLimitDef } from "./LoadLimit";

/** @internal */ const _ASSERT = typeof ASSERT === "undefined" ? false : ASSERT;

/**
 * A joint edge is used to connect bodies and joints together in a joint graph
 * where each body is a node and each joint is an edge. A joint edge belongs to
 * a doubly linked list maintained in each attached body. Each joint has two
 * joint nodes, one for each attached body.
 */
export class JointEdge {
  /**
   * provides quick access to the other body attached.
   */
  other: Body | null = null;
  /**
   * the joint
   */
  joint: Joint | null = null;
  /**
   * prev the previous joint edge in the body's joint list
   */
  prev: JointEdge | null = null;
  /**
   * the next joint edge in the body's joint list
   */
  next: JointEdge | null = null;
}

/**
 * Joint definitions are used to construct joints.
 */
export interface JointOpt {
  /**
   * Use this to attach application specific data to your joints.
   */
  userData?: any;
  /**
   * Set this flag to true if the attached bodies
   * should collide.
   */
  collideConnected?: boolean;

  /**
   * Load limit (限重) in Newtons: the maximum reaction force (tension /
   * load) this joint may carry. After a step whose reaction force is
   * strictly greater than the limit, the joint is marked broken and removed
   * from the world; the next step is no longer constrained by it.
   *
   * Defaults to `Infinity`, i.e. the joint never breaks. The same rating may
   * instead be carried by either attached body (for example a weight-limit
   * sign mounted on a static hook); the smallest configured rating governs.
   * Aliases accepted from scene data include `weightLimit`, `maxLoad`,
   * `tensionLimit` and `breakForce`.
   */
  loadLimit?: number;

  /** Styling for dev-tools. */
  style?: Style;
}

/**
 * Joint definitions are used to construct joints.
 */
export interface JointDef extends JointOpt {
  /**
   * The first attached body.
   */
  bodyA: Body;
  /**
   * The second attached body.
   */
  bodyB: Body;
}

/** @internal */ const DEFAULTS = {
  userData: null,
  collideConnected: false,
};

/**
 * The base joint class. Joints are used to constraint two bodies together in
 * various fashions. Some joints also feature limits and motors.
 */
export abstract class Joint {
  /** @internal */ m_type: string = "unknown-joint";

  /** @internal */ m_bodyA: Body;
  /** @internal */ m_bodyB: Body;

  /** @internal */ m_collideConnected: boolean;

  /** @internal */ m_prev: Joint | null = null;
  /** @internal */ m_next: Joint | null = null;

  /** @internal */ m_edgeA: JointEdge = new JointEdge();
  /** @internal */ m_edgeB: JointEdge = new JointEdge();

  /** @internal */ m_islandFlag: boolean = false;
  /** @internal */ m_userData: unknown;

  /** @internal Load limit in Newtons; Infinity means the joint never breaks. */
  m_loadLimit: number = Number.POSITIVE_INFINITY;

  /** @internal Set when the load limit was exceeded and the joint is released. */
  m_broken: boolean = false;

  /** @internal Set once the joint has been removed from the world list. */
  m_destroyed: boolean = false;

  /** Styling for dev-tools. */
  style: Style = {};

  /** @hidden @experimental Similar to userData, but used by dev-tools or runtime environment. */
  appData: Record<string, any> = {};

  constructor(def: JointDef);
  constructor(def: JointOpt, bodyA: Body, bodyB: Body);
  constructor(def: JointDef | JointOpt, bodyA?: Body, bodyB?: Body) {
    bodyA = "bodyA" in def ? def.bodyA : bodyA;
    bodyB = "bodyB" in def ? def.bodyB : bodyB;

    if (_ASSERT) console.assert(!!bodyA);
    if (_ASSERT) console.assert(!!bodyB);
    if (_ASSERT) console.assert(bodyA != bodyB);

    this.m_bodyA = bodyA!;
    this.m_bodyB = bodyB!;

    this.m_collideConnected = !!def.collideConnected;
    this.m_userData = def.userData;

    this.m_loadLimit = readLoadLimitDef(def);

    if (typeof def.style === "object" && def.style !== null) {
      this.style = def.style;
    }
  }

  /**
   * Short-cut function to determine if either body is inactive.
   */
  isActive(): boolean {
    return this.m_bodyA.isActive() && this.m_bodyB.isActive();
  }

  /**
   * Get the type of the concrete joint.
   */
  getType(): string {
    return this.m_type;
  }

  /**
   * Get the first body attached to this joint.
   */
  getBodyA(): Body {
    return this.m_bodyA;
  }

  /**
   * Get the second body attached to this joint.
   */
  getBodyB(): Body {
    return this.m_bodyB;
  }

  /**
   * Get the next joint the world joint list.
   */
  getNext(): Joint {
    return this.m_next;
  }

  getUserData(): unknown {
    return this.m_userData;
  }

  setUserData(data: unknown): void {
    this.m_userData = data;
  }

  /**
   * Get the load limit (限重) in Newtons. `Infinity` means no limit is
   * configured and the joint never breaks on overload.
   */
  getLoadLimit(): number {
    return this.m_loadLimit;
  }

  /**
   * Set the load limit (限重) in Newtons. Pass `Infinity` (or a negative /
   * non-finite value) to disable overload release.
   */
  setLoadLimit(limit: number): void {
    this.m_loadLimit = normalizeLoadLimit(limit);
  }

  /**
   * Property-style access to {@link Joint.getLoadLimit} /
   * {@link Joint.setLoadLimit}.
   */
  get loadLimit(): number {
    return this.m_loadLimit;
  }

  set loadLimit(value: number) {
    this.setLoadLimit(value);
  }

  /** Alias for {@link Joint.loadLimit} (weight-limit wording). */
  get weightLimit(): number {
    return this.m_loadLimit;
  }

  set weightLimit(value: number) {
    this.setLoadLimit(value);
  }

  /** Alias for {@link Joint.loadLimit}. */
  get maxLoad(): number {
    return this.m_loadLimit;
  }

  set maxLoad(value: number) {
    this.setLoadLimit(value);
  }

  /** Alias for {@link Joint.loadLimit}. */
  get tensionLimit(): number {
    return this.m_loadLimit;
  }

  set tensionLimit(value: number) {
    this.setLoadLimit(value);
  }

  /** Alias for {@link Joint.loadLimit}. */
  get breakForce(): number {
    return this.m_loadLimit;
  }

  set breakForce(value: number) {
    this.setLoadLimit(value);
  }

  /**
   * Whether this joint was released because the reaction force exceeded its
   * effective load limit. The joint is removed from the world at the end of
   * the step in which the overload was detected.
   */
  isBroken(): boolean {
    return this.m_broken;
  }

  /** @internal Mark the joint as released by the load-limit check. */
  _markBroken(): void {
    this.m_broken = true;
  }

  /** @internal Whether the joint has already been removed from the world. */
  isDestroyed(): boolean {
    return this.m_destroyed;
  }

  /**
   * Get collide connected. Note: modifying the collide connect flag won't work
   * correctly because the flag is only checked when fixture AABBs begin to
   * overlap.
   */
  getCollideConnected(): boolean {
    return this.m_collideConnected;
  }

  /**
   * Get the anchor point on bodyA in world coordinates.
   */
  abstract getAnchorA(): Vec2;

  /**
   * Get the anchor point on bodyB in world coordinates.
   */
  abstract getAnchorB(): Vec2;

  /**
   * Get the reaction force on bodyB at the joint anchor in Newtons.
   */
  abstract getReactionForce(inv_dt: number): Vec2;

  /**
   * Get the reaction torque on bodyB in N*m.
   */
  abstract getReactionTorque(inv_dt: number): number;

  /**
   * Shift the origin for any points stored in world coordinates.
   */
  shiftOrigin(newOrigin: Vec2Value): void {}

  abstract initVelocityConstraints(step: TimeStep): void;

  abstract solveVelocityConstraints(step: TimeStep): void;

  /**
   * This returns true if the position errors are within tolerance.
   */
  abstract solvePositionConstraints(step: TimeStep): boolean;

  /**
   * @hidden @experimental
   * Update joint with new props.
   */
  abstract _reset(def: Partial<JointDef>): void;

  /**
   * @internal @deprecated
   * Temporary for backward compatibility, will be removed.
   */
  _resetAnchors(def: any): void {
    return this._reset(def);
  }
}
