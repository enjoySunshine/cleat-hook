/*
 * Planck.js — load limit (限重) support.
 *
 * A load limit is the maximum reaction force (tension / load, in Newtons)
 * that a rope-like constraint may carry, or the rating printed on a
 * weight-limit sign mounted on one of the attached bodies (for example a
 * static hook). When the reaction force measured for a finished time step is
 * strictly greater than the effective limit, the joint is released: it is
 * marked broken and removed from the world after the step, so the step in
 * which the limit was exceeded is still solved by the rope and only the
 * following step is unconstrained.
 */

import type { Joint } from "./Joint";
import type { Body } from "./Body";

/**
 * Aliases accepted when a load limit is read from a definition or scene
 * data. The canonical name is `loadLimit`; the rest cover the wording used
 * by scene files and other physics APIs.
 */
const LOAD_LIMIT_KEYS = [
  "loadLimit",
  "weightLimit",
  "loadLimitValue",
  "maxLoad",
  "loadMax",
  "maxWeight",
  "weightMax",
  "weightCapacity",
  "capacity",
  "limitLoad",
  "loadRating",
  "rating",
  "tensionLimit",
  "forceLimit",
  "forceThreshold",
  "maxTension",
  "overloadLimit",
  "breakingForce",
  "breakForce",
  "breakingLoad",
  "safeLoad",
  "strength",
  "limit",
] as const;

/**
 * Normalize a configured load limit to a non-negative finite number of
 * Newtons. `undefined`, `null`, non-numbers, `NaN` and negative values mean
 * "no limit" (`Number.POSITIVE_INFINITY`). A value of `0` is a valid limit
 * that releases the joint as soon as any positive reaction force occurs.
 */
export function normalizeLoadLimit(value: unknown): number {
  if (typeof value === "number" && Number.isFinite(value) && value >= 0) {
    return value;
  }
  return Number.POSITIVE_INFINITY;
}

/**
 * Read a load limit from a definition/scene object, checking the canonical
 * `loadLimit` field and the accepted aliases (including a nested
 * `userData`/`appData` bag).
 */
export function readLoadLimitDef(def: unknown): number {
  if (!def || typeof def !== "object") {
    return Number.POSITIVE_INFINITY;
  }
  const data = def as Record<string, any>;
  for (const key of LOAD_LIMIT_KEYS) {
    if (typeof data[key] === "number") {
      return normalizeLoadLimit(data[key]);
    }
  }
  const bags = [data.userData, data.appData];
  for (const bag of bags) {
    if (bag && typeof bag === "object") {
      for (const key of LOAD_LIMIT_KEYS) {
        if (typeof (bag as Record<string, any>)[key] === "number") {
          return normalizeLoadLimit((bag as Record<string, any>)[key]);
        }
      }
    }
  }
  return Number.POSITIVE_INFINITY;
}

/**
 * Collect every rating that can govern a joint: the joint's own load limit
 * and the limits carried by either attached body (including their
 * userData/appData bags). The smallest finite rating wins; when nothing is
 * configured the result is `Infinity` and the joint never breaks.
 */
export function getEffectiveLoadLimit(joint: Joint): number {
  let limit = joint.getLoadLimit();

  const bodies: Array<Body | null> = [joint.getBodyA(), joint.getBodyB()];
  for (const body of bodies) {
    if (!body) {
      continue;
    }
    const bodyLimit = body.getLoadLimit();
    if (Number.isFinite(bodyLimit) && bodyLimit < limit) {
      limit = bodyLimit;
    }
    const userData = body.getUserData() as any;
    if (userData && typeof userData === "object") {
      const fromUserData = readLoadLimitDef(userData);
      if (Number.isFinite(fromUserData) && fromUserData < limit) {
        limit = fromUserData;
      }
    }
    const appData = body.appData as Record<string, any> | undefined;
    if (appData) {
      const fromAppData = readLoadLimitDef(appData);
      if (Number.isFinite(fromAppData) && fromAppData < limit) {
        limit = fromAppData;
      }
    }
  }

  const jointUserData = joint.getUserData() as any;
  if (jointUserData && typeof jointUserData === "object") {
    const fromUserData = readLoadLimitDef(jointUserData);
    if (Number.isFinite(fromUserData) && fromUserData < limit) {
      limit = fromUserData;
    }
  }

  return limit;
}
