// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/math.js
function easeInOut(t) {
  return t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
}
var Vec3 = class _Vec3 {
  constructor(x, y, z) {
    this.x = x;
    this.y = y;
    this.z = z;
  }
  static zeros() {
    return new _Vec3(0, 0, 0);
  }
  add(other) {
    return new _Vec3(this.x + other.x, this.y + other.y, this.z + other.z);
  }
  subtract(other) {
    return new _Vec3(this.x - other.x, this.y - other.y, this.z - other.z);
  }
  length() {
    return Math.sqrt(this.x * this.x + this.y * this.y + this.z * this.z);
  }
  // Normalize this vector in-place (mutates this object)
  normalize() {
    const len = this.length();
    if (len === 0) {
      this.x = 0;
      this.y = 0;
      this.z = 0;
    } else {
      const invLen = 1 / len;
      this.x *= invLen;
      this.y *= invLen;
      this.z *= invLen;
    }
    return this;
  }
  cross(other) {
    return new _Vec3(this.y * other.z - this.z * other.y, this.z * other.x - this.x * other.z, this.x * other.y - this.y * other.x);
  }
  dot(other) {
    return this.x * other.x + this.y * other.y + this.z * other.z;
  }
  scale(scalar) {
    return new _Vec3(this.x * scalar, this.y * scalar, this.z * scalar);
  }
  // Set this vector's components from another vector (in-place mutation)
  set(other) {
    this.x = other.x;
    this.y = other.y;
    this.z = other.z;
    return this;
  }
  setXYZ(x, y, z) {
    this.x = x;
    this.y = y;
    this.z = z;
    return this;
  }
  // out = a - b (no allocation)
  static subtractInto(a, b, out) {
    out.x = a.x - b.x;
    out.y = a.y - b.y;
    out.z = a.z - b.z;
    return out;
  }
  // out = a × b (no allocation). Safe when out === a or out === b.
  static crossInto(a, b, out) {
    const ax = a.x, ay = a.y, az = a.z;
    const bx = b.x, by = b.y, bz = b.z;
    out.x = ay * bz - az * by;
    out.y = az * bx - ax * bz;
    out.z = ax * by - ay * bx;
    return out;
  }
  // Read translation from Mat4 values array (column-major) into out.
  static setFromMat4Translation(m, out) {
    out.x = m[12];
    out.y = m[13];
    out.z = m[14];
    return out;
  }
  // Transform normal by the upper-left 3x3 of a Mat4 (column-major) into out.
  // Safe when out === normal.
  static transformMat4RotationInto(normal, m, out) {
    const nx = normal.x, ny = normal.y, nz = normal.z;
    out.x = m[0] * nx + m[4] * ny + m[8] * nz;
    out.y = m[1] * nx + m[5] * ny + m[9] * nz;
    out.z = m[2] * nx + m[6] * ny + m[10] * nz;
    return out;
  }
  // out = (x, y, -z): right-handed Y-up ↔ left-handed Y-up (involutive). Safe when out === v.
  static mirrorZInto(v, out) {
    out.x = v.x;
    out.y = v.y;
    out.z = -v.z;
    return out;
  }
  static mirrorZ(v) {
    return new _Vec3(v.x, v.y, -v.z);
  }
  // In-place normalize returning length squared info via Vec3. Alias for normalize() but explicit.
  normalizeInPlace() {
    return this.normalize();
  }
};
var Quat = class _Quat {
  constructor(x, y, z, w) {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
  }
  static identity() {
    return new _Quat(0, 0, 0, 1);
  }
  add(other) {
    return new _Quat(this.x + other.x, this.y + other.y, this.z + other.z, this.w + other.w);
  }
  clone() {
    return new _Quat(this.x, this.y, this.z, this.w);
  }
  multiply(other) {
    return new _Quat(this.w * other.x + this.x * other.w + this.y * other.z - this.z * other.y, this.w * other.y - this.x * other.z + this.y * other.w + this.z * other.x, this.w * other.z + this.x * other.y - this.y * other.x + this.z * other.w, this.w * other.w - this.x * other.x - this.y * other.y - this.z * other.z);
  }
  // Conjugate this quaternion in-place (mutates this object)
  // Conjugate (inverse for unit quaternions): (x, y, z, w) -> (-x, -y, -z, w)
  conjugate() {
    this.x = -this.x;
    this.y = -this.y;
    this.z = -this.z;
    return this;
  }
  length() {
    return Math.sqrt(this.x * this.x + this.y * this.y + this.z * this.z + this.w * this.w);
  }
  // Normalize this quaternion in-place (mutates this object)
  normalize() {
    const len = this.length();
    if (len === 0) {
      this.x = 0;
      this.y = 0;
      this.z = 0;
      this.w = 1;
    } else {
      const invLen = 1 / len;
      this.x *= invLen;
      this.y *= invLen;
      this.z *= invLen;
      this.w *= invLen;
    }
    return this;
  }
  // Static method: create quaternion from rotation axis and angle
  static fromAxisAngle(axis, angle) {
    const nx = axis.x;
    const ny = axis.y;
    const nz = axis.z;
    const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
    const invLen = len > 0 ? 1 / len : 0;
    const normalizedX = nx * invLen;
    const normalizedY = ny * invLen;
    const normalizedZ = nz * invLen;
    const halfAngle = angle * 0.5;
    const sinHalf = Math.sin(halfAngle);
    const cosHalf = Math.cos(halfAngle);
    return new _Quat(normalizedX * sinHalf, normalizedY * sinHalf, normalizedZ * sinHalf, cosHalf);
  }
  toArray() {
    return [this.x, this.y, this.z, this.w];
  }
  // Set this quaternion's components from another quaternion (in-place mutation)
  set(other) {
    this.x = other.x;
    this.y = other.y;
    this.z = other.z;
    this.w = other.w;
    return this;
  }
  // Spherical linear interpolation between two quaternions
  static slerp(a, b, t) {
    let cos = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    let bx = b.x, by = b.y, bz = b.z, bw = b.w;
    if (cos < 0) {
      cos = -cos;
      bx = -bx;
      by = -by;
      bz = -bz;
      bw = -bw;
    }
    if (cos > 0.9995) {
      const x = a.x + t * (bx - a.x);
      const y = a.y + t * (by - a.y);
      const z = a.z + t * (bz - a.z);
      const w = a.w + t * (bw - a.w);
      const invLen = 1 / Math.hypot(x, y, z, w);
      return new _Quat(x * invLen, y * invLen, z * invLen, w * invLen);
    }
    const theta0 = Math.acos(cos);
    const sinTheta0 = Math.sin(theta0);
    const theta = theta0 * t;
    const s0 = Math.sin(theta0 - theta) / sinTheta0;
    const s1 = Math.sin(theta) / sinTheta0;
    return new _Quat(s0 * a.x + s1 * bx, s0 * a.y + s1 * by, s0 * a.z + s1 * bz, s0 * a.w + s1 * bw);
  }
  // out = a * b (quaternion multiplication, rotation composition).
  // Safe when out === a or out === b.
  static multiplyInto(a, b, out) {
    const ax = a.x, ay = a.y, az = a.z, aw = a.w;
    const bx = b.x, by = b.y, bz = b.z, bw = b.w;
    out.x = aw * bx + ax * bw + ay * bz - az * by;
    out.y = aw * by - ax * bz + ay * bw + az * bx;
    out.z = aw * bz + ax * by - ay * bx + az * bw;
    out.w = aw * bw - ax * bx - ay * by - az * bz;
    return out;
  }
  // out = quat from axis (unnormalized) and angle.
  static fromAxisAngleInto(ax, ay, az, angle, out) {
    const len = Math.sqrt(ax * ax + ay * ay + az * az);
    const invLen = len > 0 ? 1 / len : 0;
    const nx = ax * invLen, ny = ay * invLen, nz = az * invLen;
    const half = angle * 0.5;
    const s = Math.sin(half), c = Math.cos(half);
    out.x = nx * s;
    out.y = ny * s;
    out.z = nz * s;
    out.w = c;
    return out;
  }
  // out = slerp(a, b, t). Safe when out === a or out === b.
  static slerpInto(a, b, t, out) {
    let cos = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    let bx = b.x, by = b.y, bz = b.z, bw = b.w;
    if (cos < 0) {
      cos = -cos;
      bx = -bx;
      by = -by;
      bz = -bz;
      bw = -bw;
    }
    if (cos > 0.9995) {
      const x = a.x + t * (bx - a.x);
      const y = a.y + t * (by - a.y);
      const z = a.z + t * (bz - a.z);
      const w = a.w + t * (bw - a.w);
      const invLen = 1 / Math.hypot(x, y, z, w);
      out.x = x * invLen;
      out.y = y * invLen;
      out.z = z * invLen;
      out.w = w * invLen;
      return out;
    }
    const theta0 = Math.acos(cos);
    const sinTheta0 = Math.sin(theta0);
    const theta = theta0 * t;
    const s0 = Math.sin(theta0 - theta) / sinTheta0;
    const s1 = Math.sin(theta) / sinTheta0;
    out.x = s0 * a.x + s1 * bx;
    out.y = s0 * a.y + s1 * by;
    out.z = s0 * a.z + s1 * bz;
    out.w = s0 * a.w + s1 * bw;
    return out;
  }
  setXYZW(x, y, z, w) {
    this.x = x;
    this.y = y;
    this.z = z;
    this.w = w;
    return this;
  }
  setIdentity() {
    this.x = 0;
    this.y = 0;
    this.z = 0;
    this.w = 1;
    return this;
  }
  // Convert Euler angles to quaternion (ZXY order, left-handed, PMX format)
  static fromEuler(rotX, rotY, rotZ) {
    const cx = Math.cos(rotX * 0.5);
    const sx = Math.sin(rotX * 0.5);
    const cy = Math.cos(rotY * 0.5);
    const sy = Math.sin(rotY * 0.5);
    const cz = Math.cos(rotZ * 0.5);
    const sz = Math.sin(rotZ * 0.5);
    const w = cy * cx * cz + sy * sx * sz;
    const x = cy * sx * cz + sy * cx * sz;
    const y = sy * cx * cz - cy * sx * sz;
    const z = cy * cx * sz - sy * sx * cz;
    return new _Quat(x, y, z, w).normalize();
  }
  // 4D dot product. Negative means a and b are on opposite hemispheres (same rotation
  // when |dot| ≈ 1 either way — quaternion double cover).
  static dot(a, b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  }
  // Rotation angle between a and b in radians, insensitive to double cover.
  static angleTo(a, b) {
    const d = Math.abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
    return 2 * Math.acos(Math.min(1, d));
  }
  // out = conjugate of q (inverse for unit quaternions), without mutating q. Safe when out === q.
  static conjugateInto(q, out) {
    out.x = -q.x;
    out.y = -q.y;
    out.z = -q.z;
    out.w = q.w;
    return out;
  }
  // out = normalized lerp from a to b, taking the shorter path (negates b when dot < 0).
  // Cheaper than slerp; non-constant angular velocity. Safe when out === a or out === b.
  static nlerpInto(a, b, t, out) {
    const d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    const s = d < 0 ? -1 : 1;
    const x = a.x + (b.x * s - a.x) * t;
    const y = a.y + (b.y * s - a.y) * t;
    const z = a.z + (b.z * s - a.z) * t;
    const w = a.w + (b.w * s - a.w) * t;
    const invLen = 1 / Math.hypot(x, y, z, w);
    out.x = x * invLen;
    out.y = y * invLen;
    out.z = z * invLen;
    out.w = w * invLen;
    return out;
  }
  static nlerp(a, b, t) {
    return _Quat.nlerpInto(a, b, t, new _Quat(0, 0, 0, 1));
  }
  // out = v rotated by unit quaternion q (no matrix, no allocation). Safe when out === v.
  static rotateVecInto(q, v, out) {
    const qx = q.x, qy = q.y, qz = q.z, qw = q.w;
    const vx = v.x, vy = v.y, vz = v.z;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    out.x = vx + qw * tx + qy * tz - qz * ty;
    out.y = vy + qw * ty + qz * tx - qx * tz;
    out.z = vz + qw * tz + qx * ty - qy * tx;
    return out;
  }
  static rotateVec(q, v) {
    return _Quat.rotateVecInto(q, v, new Vec3(0, 0, 0));
  }
  // out = v rotated by the inverse (conjugate) of unit quaternion q. Safe when out === v.
  static rotateVecInvInto(q, v, out) {
    const qx = -q.x, qy = -q.y, qz = -q.z, qw = q.w;
    const vx = v.x, vy = v.y, vz = v.z;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    out.x = vx + qw * tx + qy * tz - qz * ty;
    out.y = vy + qw * ty + qz * tx - qx * tz;
    out.z = vz + qw * tz + qx * ty - qy * tx;
    return out;
  }
  static rotateVecInv(q, v) {
    return _Quat.rotateVecInvInto(q, v, new Vec3(0, 0, 0));
  }
  // out = shortest-arc rotation taking unit vector `from` to unit vector `to`.
  // Matches Babylon's FromUnitVectorsToRef exactly, including the near-antiparallel
  // branch (w = 1 + dot < 0.001 → 180° about a perpendicular picked the same way).
  static fromUnitVectorsInto(from, to, out) {
    const r = from.x * to.x + from.y * to.y + from.z * to.z + 1;
    if (r < 1e-3) {
      if (Math.abs(from.x) > Math.abs(from.z)) {
        out.setXYZW(-from.y, from.x, 0, 0);
      } else {
        out.setXYZW(0, -from.z, from.y, 0);
      }
    } else {
      out.setXYZW(from.y * to.z - from.z * to.y, from.z * to.x - from.x * to.z, from.x * to.y - from.y * to.x, r);
    }
    const invLen = 1 / Math.sqrt(out.x * out.x + out.y * out.y + out.z * out.z + out.w * out.w);
    out.setXYZW(out.x * invLen, out.y * invLen, out.z * invLen, out.w * invLen);
    return out;
  }
  static fromUnitVectors(from, to) {
    return _Quat.fromUnitVectorsInto(from, to, new _Quat(0, 0, 0, 1));
  }
  // out = rotation taking the standard basis onto the orthonormal axes x, y, z
  // (the columns of the column-major rotation matrix): rotateVec(out, (1,0,0)) = x, etc.
  static fromBasisInto(x, y, z, out) {
    const m00 = x.x, m01 = x.y, m02 = x.z;
    const m10 = y.x, m11 = y.y, m12 = y.z;
    const m20 = z.x, m21 = z.y, m22 = z.z;
    const trace = m00 + m11 + m22;
    if (trace > 0) {
      const s = 0.5 / Math.sqrt(trace + 1);
      out.setXYZW((m12 - m21) * s, (m20 - m02) * s, (m01 - m10) * s, 0.25 / s);
    } else if (m00 > m11 && m00 > m22) {
      const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
      out.setXYZW(0.25 * s, (m10 + m01) / s, (m20 + m02) / s, (m12 - m21) / s);
    } else if (m11 > m22) {
      const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
      out.setXYZW((m10 + m01) / s, 0.25 * s, (m21 + m12) / s, (m20 - m02) / s);
    } else {
      const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
      out.setXYZW((m20 + m02) / s, (m21 + m12) / s, 0.25 * s, (m01 - m10) / s);
    }
    return out;
  }
  static fromBasis(x, y, z) {
    return _Quat.fromBasisInto(x, y, z, new _Quat(0, 0, 0, 1));
  }
  // out = twist component of q around unit axis `a`, so that q = swing · twist
  // (swing = Quat.multiply(q, conjugate(twist))). Singular when q is ~180° about an
  // axis perpendicular to `a` — returns identity there.
  static twistAroundAxisInto(q, a, out) {
    const d = q.x * a.x + q.y * a.y + q.z * a.z;
    const px = a.x * d;
    const py = a.y * d;
    const pz = a.z * d;
    const len = Math.sqrt(px * px + py * py + pz * pz + q.w * q.w);
    if (len < 1e-8) {
      out.setIdentity();
      return out;
    }
    out.setXYZW(px / len, py / len, pz / len, q.w / len);
    return out;
  }
  static twistAroundAxis(q, a) {
    return _Quat.twistAroundAxisInto(q, a, new _Quat(0, 0, 0, 1));
  }
  // out = orientation looking along `forward` (mapped to local +Z, the engine's LH forward)
  // with local +Y toward `up`. Falls back to a reference up when forward ∥ up.
  static lookRotationInto(forward, up, out) {
    let zx = forward.x, zy = forward.y, zz = forward.z;
    const zl = Math.sqrt(zx * zx + zy * zy + zz * zz);
    if (zl === 0)
      return out.setIdentity();
    const zi = 1 / zl;
    zx *= zi;
    zy *= zi;
    zz *= zi;
    let xx = up.y * zz - up.z * zy;
    let xy = up.z * zx - up.x * zz;
    let xz = up.x * zy - up.y * zx;
    let xl = Math.sqrt(xx * xx + xy * xy + xz * xz);
    if (xl < 1e-8) {
      const uy = Math.abs(zy) < 0.99 ? 1 : 0;
      const ux = 1 - uy;
      xx = uy * zz;
      xy = -ux * zz;
      xz = ux * zy - uy * zx;
      xl = Math.sqrt(xx * xx + xy * xy + xz * xz);
    }
    const xi = 1 / xl;
    xx *= xi;
    xy *= xi;
    xz *= xi;
    const yx = zy * xz - zz * xy;
    const yy = zz * xx - zx * xz;
    const yz = zx * xy - zy * xx;
    _lookX.setXYZ(xx, xy, xz);
    _lookY.setXYZ(yx, yy, yz);
    _lookZ.setXYZ(zx, zy, zz);
    return _Quat.fromBasisInto(_lookX, _lookY, _lookZ, out);
  }
  static lookRotation(forward, up) {
    return _Quat.lookRotationInto(forward, up, new _Quat(0, 0, 0, 1));
  }
  // out = q with the Z axis mirrored: right-handed Y-up ↔ left-handed Y-up
  // (conjugation by the Z-mirror; involutive). Pairs with Vec3.mirrorZInto. Safe when out === q.
  static mirrorZInto(q, out) {
    out.x = -q.x;
    out.y = -q.y;
    out.z = q.z;
    out.w = q.w;
    return out;
  }
  static mirrorZ(q) {
    return new _Quat(-q.x, -q.y, q.z, q.w);
  }
  // out = quaternion from euler angles (radians) applied in the given intrinsic order.
  // fromEulerOrderInto(x, y, z, "YXZ", out) matches Quat.fromEuler (the MMD/PMX convention).
  static fromEulerOrderInto(x, y, z, order, out) {
    out.setIdentity();
    for (let i = 0; i < 3; i++) {
      const axis = order.charCodeAt(i) - 88;
      const angle = axis === 0 ? x : axis === 1 ? y : z;
      const half = angle * 0.5;
      const s = Math.sin(half);
      const c = Math.cos(half);
      const ax = out.x, ay = out.y, az = out.z, aw = out.w;
      if (axis === 0) {
        out.x = aw * s + ax * c;
        out.y = ay * c + az * s;
        out.z = az * c - ay * s;
        out.w = aw * c - ax * s;
      } else if (axis === 1) {
        out.x = ax * c - az * s;
        out.y = aw * s + ay * c;
        out.z = az * c + ax * s;
        out.w = aw * c - ay * s;
      } else {
        out.x = ax * c + ay * s;
        out.y = ay * c - ax * s;
        out.z = aw * s + az * c;
        out.w = aw * c - az * s;
      }
    }
    return out;
  }
  static fromEulerOrder(x, y, z, order) {
    return _Quat.fromEulerOrderInto(x, y, z, order, new _Quat(0, 0, 0, 1));
  }
  // Extract euler angles (radians) in the given intrinsic order into out (out.x/y/z = rotation
  // about X/Y/Z). At gimbal lock (middle angle ±90°) the split between first and third angle is
  // ambiguous; the third is set to 0.
  static toEulerOrderInto(q, order, out) {
    Mat4.fromQuatInto(q.x, q.y, q.z, q.w, _eulerMat, 0);
    const m = _eulerMat;
    const m11 = m[0], m12 = m[4], m13 = m[8];
    const m21 = m[1], m22 = m[5], m23 = m[9];
    const m31 = m[2], m32 = m[6], m33 = m[10];
    const clamp = (v) => v < -1 ? -1 : v > 1 ? 1 : v;
    switch (order) {
      case "XYZ":
        out.y = Math.asin(clamp(m13));
        if (Math.abs(m13) < 0.9999999) {
          out.x = Math.atan2(-m23, m33);
          out.z = Math.atan2(-m12, m11);
        } else {
          out.x = Math.atan2(m32, m22);
          out.z = 0;
        }
        break;
      case "YXZ":
        out.x = Math.asin(-clamp(m23));
        if (Math.abs(m23) < 0.9999999) {
          out.y = Math.atan2(m13, m33);
          out.z = Math.atan2(m21, m22);
        } else {
          out.y = Math.atan2(-m31, m11);
          out.z = 0;
        }
        break;
      case "ZXY":
        out.x = Math.asin(clamp(m32));
        if (Math.abs(m32) < 0.9999999) {
          out.y = Math.atan2(-m31, m33);
          out.z = Math.atan2(-m12, m22);
        } else {
          out.y = 0;
          out.z = Math.atan2(m21, m11);
        }
        break;
      case "ZYX":
        out.y = Math.asin(-clamp(m31));
        if (Math.abs(m31) < 0.9999999) {
          out.x = Math.atan2(m32, m33);
          out.z = Math.atan2(m21, m11);
        } else {
          out.x = 0;
          out.z = Math.atan2(-m12, m22);
        }
        break;
      case "YZX":
        out.z = Math.asin(clamp(m21));
        if (Math.abs(m21) < 0.9999999) {
          out.x = Math.atan2(-m23, m22);
          out.y = Math.atan2(-m31, m11);
        } else {
          out.x = 0;
          out.y = Math.atan2(m13, m33);
        }
        break;
      case "XZY":
        out.z = Math.asin(-clamp(m12));
        if (Math.abs(m12) < 0.9999999) {
          out.x = Math.atan2(m32, m22);
          out.y = Math.atan2(m13, m11);
        } else {
          out.x = Math.atan2(-m23, m33);
          out.y = 0;
        }
        break;
    }
    return out;
  }
  static toEulerOrder(q, order) {
    return _Quat.toEulerOrderInto(q, order, new Vec3(0, 0, 0));
  }
};
var Mat4 = class _Mat4 {
  constructor(values) {
    this.values = values;
  }
  static identity() {
    return new _Mat4(new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]));
  }
  // Perspective matrix for LEFT-HANDED coordinate system (Z+ forward)
  // For left-handed: Z goes from 0 (near) to 1 (far), +Z is forward
  // Zero-alloc perspective into an existing column-major array (same values as perspective).
  static perspectiveInto(out, fov, aspect, near, far) {
    const f = 1 / Math.tan(fov / 2);
    const rangeInv = 1 / (far - near);
    out[0] = f / aspect;
    out[1] = 0;
    out[2] = 0;
    out[3] = 0;
    out[4] = 0;
    out[5] = f;
    out[6] = 0;
    out[7] = 0;
    out[8] = 0;
    out[9] = 0;
    out[10] = (far + near) * rangeInv;
    out[11] = 1;
    out[12] = 0;
    out[13] = 0;
    out[14] = -near * far * rangeInv * 2;
    out[15] = 0;
  }
  static perspective(fov, aspect, near, far) {
    const m = new _Mat4(new Float32Array(16));
    _Mat4.perspectiveInto(m.values, fov, aspect, near, far);
    return m;
  }
  // Zero-alloc LH lookAt into an existing column-major array (scalar math, no Vec3 temps;
  // identical result to lookAt: forward=norm(target-eye), right=norm(up×forward), up=norm(forward×right)).
  static lookAtInto(out, ex, ey, ez, tx, ty, tz, ux, uy, uz) {
    let fx = tx - ex, fy = ty - ey, fz = tz - ez;
    const fl = Math.sqrt(fx * fx + fy * fy + fz * fz);
    const fi = fl > 0 ? 1 / fl : 0;
    fx *= fi;
    fy *= fi;
    fz *= fi;
    let rx = uy * fz - uz * fy, ry = uz * fx - ux * fz, rz = ux * fy - uy * fx;
    const rl = Math.sqrt(rx * rx + ry * ry + rz * rz);
    const ri = rl > 0 ? 1 / rl : 0;
    rx *= ri;
    ry *= ri;
    rz *= ri;
    let vx = fy * rz - fz * ry, vy = fz * rx - fx * rz, vz = fx * ry - fy * rx;
    const vl = Math.sqrt(vx * vx + vy * vy + vz * vz);
    const vi = vl > 0 ? 1 / vl : 0;
    vx *= vi;
    vy *= vi;
    vz *= vi;
    out[0] = rx;
    out[1] = vx;
    out[2] = fx;
    out[3] = 0;
    out[4] = ry;
    out[5] = vy;
    out[6] = fy;
    out[7] = 0;
    out[8] = rz;
    out[9] = vz;
    out[10] = fz;
    out[11] = 0;
    out[12] = -(rx * ex + ry * ey + rz * ez);
    out[13] = -(vx * ex + vy * ey + vz * ez);
    out[14] = -(fx * ex + fy * ey + fz * ez);
    out[15] = 1;
  }
  // LookAt matrix for LEFT-HANDED coordinate system (Z+ forward)
  static lookAt(eye, target, up) {
    const m = new _Mat4(new Float32Array(16));
    _Mat4.lookAtInto(m.values, eye.x, eye.y, eye.z, target.x, target.y, target.z, up.x, up.y, up.z);
    return m;
  }
  // LH ortho, NDC depth 0=near 1=far
  static orthographicLh(left, right, bottom, top, near, far) {
    const rl = 1 / (right - left);
    const tb = 1 / (top - bottom);
    const fn = 1 / (far - near);
    return new _Mat4(new Float32Array([
      2 * rl,
      0,
      0,
      0,
      0,
      2 * tb,
      0,
      0,
      0,
      0,
      fn,
      0,
      -(right + left) * rl,
      -(top + bottom) * tb,
      -near * fn,
      1
    ]));
  }
  multiply(other) {
    const out = new Float32Array(16);
    const a = this.values;
    const b = other.values;
    for (let c = 0; c < 4; c++) {
      const b0 = b[c * 4 + 0];
      const b1 = b[c * 4 + 1];
      const b2 = b[c * 4 + 2];
      const b3 = b[c * 4 + 3];
      out[c * 4 + 0] = a[0] * b0 + a[4] * b1 + a[8] * b2 + a[12] * b3;
      out[c * 4 + 1] = a[1] * b0 + a[5] * b1 + a[9] * b2 + a[13] * b3;
      out[c * 4 + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
      out[c * 4 + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
    }
    return new _Mat4(out);
  }
  // Static method to multiply two matrix array segments directly into output array (no object creation)
  // Column-major multiplication: result = a * b
  static multiplyArrays(a, aOffset, b, bOffset, out, outOffset) {
    for (let c = 0; c < 4; c++) {
      const b0 = b[bOffset + c * 4 + 0];
      const b1 = b[bOffset + c * 4 + 1];
      const b2 = b[bOffset + c * 4 + 2];
      const b3 = b[bOffset + c * 4 + 3];
      out[outOffset + c * 4 + 0] = a[aOffset + 0] * b0 + a[aOffset + 4] * b1 + a[aOffset + 8] * b2 + a[aOffset + 12] * b3;
      out[outOffset + c * 4 + 1] = a[aOffset + 1] * b0 + a[aOffset + 5] * b1 + a[aOffset + 9] * b2 + a[aOffset + 13] * b3;
      out[outOffset + c * 4 + 2] = a[aOffset + 2] * b0 + a[aOffset + 6] * b1 + a[aOffset + 10] * b2 + a[aOffset + 14] * b3;
      out[outOffset + c * 4 + 3] = a[aOffset + 3] * b0 + a[aOffset + 7] * b1 + a[aOffset + 11] * b2 + a[aOffset + 15] * b3;
    }
  }
  clone() {
    return new _Mat4(this.values.slice());
  }
  // Write rotation matrix from quaternion into existing Float32Array (column-major).
  static fromQuatInto(x, y, z, w, out, offset = 0) {
    const x2 = x + x, y2 = y + y, z2 = z + z;
    const xx = x * x2, xy = x * y2, xz = x * z2;
    const yy = y * y2, yz = y * z2, zz = z * z2;
    const wx = w * x2, wy = w * y2, wz = w * z2;
    out[offset + 0] = 1 - (yy + zz);
    out[offset + 1] = xy + wz;
    out[offset + 2] = xz - wy;
    out[offset + 3] = 0;
    out[offset + 4] = xy - wz;
    out[offset + 5] = 1 - (xx + zz);
    out[offset + 6] = yz + wx;
    out[offset + 7] = 0;
    out[offset + 8] = xz + wy;
    out[offset + 9] = yz - wx;
    out[offset + 10] = 1 - (xx + yy);
    out[offset + 11] = 0;
    out[offset + 12] = 0;
    out[offset + 13] = 0;
    out[offset + 14] = 0;
    out[offset + 15] = 1;
  }
  // Fused local transform: out = T(bindT) · R(quat) · T(localT).
  // Result translation = bindT + R * localT; rotation column block = R.
  // Column-major. Zero allocations.
  static localTransformInto(bx, by, bz, qx, qy, qz, qw, lx, ly, lz, out) {
    const x2 = qx + qx, y2 = qy + qy, z2 = qz + qz;
    const xx = qx * x2, xy = qx * y2, xz = qx * z2;
    const yy = qy * y2, yz = qy * z2, zz = qz * z2;
    const wx = qw * x2, wy = qw * y2, wz = qw * z2;
    const m00 = 1 - (yy + zz), m01 = xy + wz, m02 = xz - wy;
    const m10 = xy - wz, m11 = 1 - (xx + zz), m12 = yz + wx;
    const m20 = xz + wy, m21 = yz - wx, m22 = 1 - (xx + yy);
    out[0] = m00;
    out[1] = m01;
    out[2] = m02;
    out[3] = 0;
    out[4] = m10;
    out[5] = m11;
    out[6] = m12;
    out[7] = 0;
    out[8] = m20;
    out[9] = m21;
    out[10] = m22;
    out[11] = 0;
    out[12] = bx + m00 * lx + m10 * ly + m20 * lz;
    out[13] = by + m01 * lx + m11 * ly + m21 * lz;
    out[14] = bz + m02 * lx + m12 * ly + m22 * lz;
    out[15] = 1;
  }
  // Write position+rotation transform into existing Float32Array.
  static fromPositionRotationInto(px, py, pz, qx, qy, qz, qw, out) {
    _Mat4.fromQuatInto(qx, qy, qz, qw, out, 0);
    out[12] = px;
    out[13] = py;
    out[14] = pz;
  }
  // Position + rotation + UNIFORM scale. Scales the rotation basis (columns 0–2) by s;
  // uniform scale keeps normals correct after the shader's normalize() (no inverse-transpose).
  static fromPositionRotationScaleInto(px, py, pz, qx, qy, qz, qw, s, out) {
    _Mat4.fromQuatInto(qx, qy, qz, qw, out, 0);
    out[0] *= s;
    out[1] *= s;
    out[2] *= s;
    out[4] *= s;
    out[5] *= s;
    out[6] *= s;
    out[8] *= s;
    out[9] *= s;
    out[10] *= s;
    out[12] = px;
    out[13] = py;
    out[14] = pz;
  }
  // In-place 4x4 inverse into out array. Returns true on success, false if singular (out untouched).
  static inverseInto(m, out) {
    const a00 = m[0], a01 = m[1], a02 = m[2], a03 = m[3];
    const a10 = m[4], a11 = m[5], a12 = m[6], a13 = m[7];
    const a20 = m[8], a21 = m[9], a22 = m[10], a23 = m[11];
    const a30 = m[12], a31 = m[13], a32 = m[14], a33 = m[15];
    const b00 = a00 * a11 - a01 * a10;
    const b01 = a00 * a12 - a02 * a10;
    const b02 = a00 * a13 - a03 * a10;
    const b03 = a01 * a12 - a02 * a11;
    const b04 = a01 * a13 - a03 * a11;
    const b05 = a02 * a13 - a03 * a12;
    const b06 = a20 * a31 - a21 * a30;
    const b07 = a20 * a32 - a22 * a30;
    const b08 = a20 * a33 - a23 * a30;
    const b09 = a21 * a32 - a22 * a31;
    const b10 = a21 * a33 - a23 * a31;
    const b11 = a22 * a33 - a23 * a32;
    let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (Math.abs(det) < 1e-10)
      return false;
    det = 1 / det;
    out[0] = (a11 * b11 - a12 * b10 + a13 * b09) * det;
    out[1] = (a02 * b10 - a01 * b11 - a03 * b09) * det;
    out[2] = (a31 * b05 - a32 * b04 + a33 * b03) * det;
    out[3] = (a22 * b04 - a21 * b05 - a23 * b03) * det;
    out[4] = (a12 * b08 - a10 * b11 - a13 * b07) * det;
    out[5] = (a00 * b11 - a02 * b08 + a03 * b07) * det;
    out[6] = (a32 * b02 - a30 * b05 - a33 * b01) * det;
    out[7] = (a20 * b05 - a22 * b02 + a23 * b01) * det;
    out[8] = (a10 * b10 - a11 * b08 + a13 * b06) * det;
    out[9] = (a01 * b08 - a00 * b10 - a03 * b06) * det;
    out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
    out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
    out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
    out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
    out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
    out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;
    return true;
  }
  // Copy only the rotation (upper-left 3x3) of src into dst, zero out translation, identity w.
  // Column-major in both.
  static copyRotationInto(src, dst) {
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
    dst[3] = 0;
    dst[4] = src[4];
    dst[5] = src[5];
    dst[6] = src[6];
    dst[7] = 0;
    dst[8] = src[8];
    dst[9] = src[9];
    dst[10] = src[10];
    dst[11] = 0;
    dst[12] = 0;
    dst[13] = 0;
    dst[14] = 0;
    dst[15] = 1;
  }
  static fromQuat(x, y, z, w) {
    const out = new Float32Array(16);
    const x2 = x + x, y2 = y + y, z2 = z + z;
    const xx = x * x2, xy = x * y2, xz = x * z2;
    const yy = y * y2, yz = y * z2, zz = z * z2;
    const wx = w * x2, wy = w * y2, wz = w * z2;
    out[0] = 1 - (yy + zz);
    out[1] = xy + wz;
    out[2] = xz - wy;
    out[3] = 0;
    out[4] = xy - wz;
    out[5] = 1 - (xx + zz);
    out[6] = yz + wx;
    out[7] = 0;
    out[8] = xz + wy;
    out[9] = yz - wx;
    out[10] = 1 - (xx + yy);
    out[11] = 0;
    out[12] = 0;
    out[13] = 0;
    out[14] = 0;
    out[15] = 1;
    return new _Mat4(out);
  }
  // Create transform matrix from position and rotation
  static fromPositionRotation(position, rotation) {
    const rotMat = _Mat4.fromQuat(rotation.x, rotation.y, rotation.z, rotation.w);
    rotMat.values[12] = position.x;
    rotMat.values[13] = position.y;
    rotMat.values[14] = position.z;
    return rotMat;
  }
  // Extract position from transform matrix
  getPosition() {
    return new Vec3(this.values[12], this.values[13], this.values[14]);
  }
  // Extract quaternion rotation from this matrix (upper-left 3x3 rotation part)
  toQuat() {
    return _Mat4.toQuatFromArray(this.values, 0);
  }
  // Extract quaternion from matrix array into an existing Quat (no allocation).
  static toQuatFromArrayInto(m, offset, out) {
    const m00 = m[offset + 0], m01 = m[offset + 4], m02 = m[offset + 8];
    const m10 = m[offset + 1], m11 = m[offset + 5], m12 = m[offset + 9];
    const m20 = m[offset + 2], m21 = m[offset + 6], m22 = m[offset + 10];
    const trace = m00 + m11 + m22;
    let x = 0, y = 0, z = 0, w = 1;
    if (trace > 0) {
      const s = Math.sqrt(trace + 1) * 2;
      w = 0.25 * s;
      x = (m21 - m12) / s;
      y = (m02 - m20) / s;
      z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
      const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
      w = (m21 - m12) / s;
      x = 0.25 * s;
      y = (m01 + m10) / s;
      z = (m02 + m20) / s;
    } else if (m11 > m22) {
      const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
      w = (m02 - m20) / s;
      x = (m01 + m10) / s;
      y = 0.25 * s;
      z = (m12 + m21) / s;
    } else {
      const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
      w = (m10 - m01) / s;
      x = (m02 + m20) / s;
      y = (m12 + m21) / s;
      z = 0.25 * s;
    }
    const invLen = 1 / Math.hypot(x, y, z, w);
    out.x = x * invLen;
    out.y = y * invLen;
    out.z = z * invLen;
    out.w = w * invLen;
    return out;
  }
  // Static method to extract quaternion from matrix array (avoids creating Mat4 object)
  static toQuatFromArray(m, offset) {
    const m00 = m[offset + 0], m01 = m[offset + 4], m02 = m[offset + 8];
    const m10 = m[offset + 1], m11 = m[offset + 5], m12 = m[offset + 9];
    const m20 = m[offset + 2], m21 = m[offset + 6], m22 = m[offset + 10];
    const trace = m00 + m11 + m22;
    let x = 0, y = 0, z = 0, w = 1;
    if (trace > 0) {
      const s = Math.sqrt(trace + 1) * 2;
      w = 0.25 * s;
      x = (m21 - m12) / s;
      y = (m02 - m20) / s;
      z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
      const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
      w = (m21 - m12) / s;
      x = 0.25 * s;
      y = (m01 + m10) / s;
      z = (m02 + m20) / s;
    } else if (m11 > m22) {
      const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
      w = (m02 - m20) / s;
      x = (m01 + m10) / s;
      y = 0.25 * s;
      z = (m12 + m21) / s;
    } else {
      const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
      w = (m10 - m01) / s;
      x = (m02 + m20) / s;
      y = (m12 + m21) / s;
      z = 0.25 * s;
    }
    const invLen = 1 / Math.hypot(x, y, z, w);
    return new Quat(x * invLen, y * invLen, z * invLen, w * invLen);
  }
  // Reset matrix to identity in place
  setIdentity() {
    const v = this.values;
    v[0] = 1;
    v[1] = 0;
    v[2] = 0;
    v[3] = 0;
    v[4] = 0;
    v[5] = 1;
    v[6] = 0;
    v[7] = 0;
    v[8] = 0;
    v[9] = 0;
    v[10] = 1;
    v[11] = 0;
    v[12] = 0;
    v[13] = 0;
    v[14] = 0;
    v[15] = 1;
    return this;
  }
  translateInPlace(tx, ty, tz) {
    this.values[12] += tx;
    this.values[13] += ty;
    this.values[14] += tz;
    return this;
  }
  // Full 4x4 matrix inverse using adjugate method
  // This works for any invertible matrix, not just orthonormal transforms
  // The previous implementation assumed orthonormal rotation matrices, which fails
  // when matrices have scaling or are not perfectly orthonormal (e.g., after
  // bone hierarchy transformations)
  inverse() {
    const m = this.values;
    const out = new Float32Array(16);
    const a00 = m[0], a01 = m[1], a02 = m[2], a03 = m[3];
    const a10 = m[4], a11 = m[5], a12 = m[6], a13 = m[7];
    const a20 = m[8], a21 = m[9], a22 = m[10], a23 = m[11];
    const a30 = m[12], a31 = m[13], a32 = m[14], a33 = m[15];
    const b00 = a00 * a11 - a01 * a10;
    const b01 = a00 * a12 - a02 * a10;
    const b02 = a00 * a13 - a03 * a10;
    const b03 = a01 * a12 - a02 * a11;
    const b04 = a01 * a13 - a03 * a11;
    const b05 = a02 * a13 - a03 * a12;
    const b06 = a20 * a31 - a21 * a30;
    const b07 = a20 * a32 - a22 * a30;
    const b08 = a20 * a33 - a23 * a30;
    const b09 = a21 * a32 - a22 * a31;
    const b10 = a21 * a33 - a23 * a31;
    const b11 = a22 * a33 - a23 * a32;
    let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (Math.abs(det) < 1e-10) {
      console.warn("Matrix is not invertible (determinant near zero)");
      return _Mat4.identity();
    }
    det = 1 / det;
    out[0] = (a11 * b11 - a12 * b10 + a13 * b09) * det;
    out[1] = (a02 * b10 - a01 * b11 - a03 * b09) * det;
    out[2] = (a31 * b05 - a32 * b04 + a33 * b03) * det;
    out[3] = (a22 * b04 - a21 * b05 - a23 * b03) * det;
    out[4] = (a12 * b08 - a10 * b11 - a13 * b07) * det;
    out[5] = (a00 * b11 - a02 * b08 + a03 * b07) * det;
    out[6] = (a32 * b02 - a30 * b05 - a33 * b01) * det;
    out[7] = (a20 * b05 - a22 * b02 + a23 * b01) * det;
    out[8] = (a10 * b10 - a11 * b08 + a13 * b06) * det;
    out[9] = (a01 * b08 - a00 * b10 - a03 * b06) * det;
    out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
    out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
    out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
    out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
    out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
    out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;
    return new _Mat4(out);
  }
};
var _eulerMat = new Float32Array(16);
var _lookX = new Vec3(0, 0, 0);
var _lookY = new Vec3(0, 0, 0);
var _lookZ = new Vec3(0, 0, 0);
var scratchMat4Values = [
  new Float32Array(16),
  new Float32Array(16),
  new Float32Array(16),
  new Float32Array(16),
  new Float32Array(16),
  new Float32Array(16)
];
var scratchVec3 = [
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0)
];
var scratchQuat = [
  new Quat(0, 0, 0, 1),
  new Quat(0, 0, 0, 1),
  new Quat(0, 0, 0, 1),
  new Quat(0, 0, 0, 1)
];

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/camera.js
var FAR_CAP = 8e3;
var FAR_MIN = 200;
var Camera = class {
  constructor(alpha, beta, radius, target, fov = Math.PI / 4) {
    this.aspect = 1;
    this.near = 0.5;
    this.far = FAR_CAP;
    this.canvas = null;
    this.inputLocked = false;
    this.isDragging = false;
    this.mouseButton = null;
    this.lastMousePos = { x: 0, y: 0 };
    this.lastTouchPos = { x: 0, y: 0 };
    this.touchIdentifier = null;
    this.isPinching = false;
    this.lastPinchDistance = 0;
    this.lastPinchMidpoint = { x: 0, y: 0 };
    this.initialPinchDistance = 0;
    this.angularSensitivity = 5e-3;
    this.panSensitivity = 2e-4;
    this.wheelPrecision = 0.01;
    this.pinchPrecision = 0.05;
    this.minZ = 0.05;
    this.maxZ = FAR_CAP;
    this.lowerBetaLimit = 1e-3;
    this.upperBetaLimit = Math.PI - 1e-3;
    this._viewMat = new Mat4(new Float32Array(16));
    this._projMat = new Mat4(new Float32Array(16));
    this.vmdDriven = false;
    this._vmdTarget = new Vec3(0, 0, 0);
    this._vmdRotation = new Vec3(0, 0, 0);
    this._vmdDistance = -45;
    this._savedFov = Math.PI / 4;
    this._quatScratch = new Float32Array(16);
    this.alpha = alpha;
    this.beta = beta;
    this.radius = radius;
    this.target = target;
    this.fov = fov;
    this.updateFarFromRadius();
    this.onMouseDown = this.onMouseDown.bind(this);
    this.onMouseMove = this.onMouseMove.bind(this);
    this.onMouseUp = this.onMouseUp.bind(this);
    this.onWheel = this.onWheel.bind(this);
    this.onContextMenu = this.onContextMenu.bind(this);
    this.onTouchStart = this.onTouchStart.bind(this);
    this.onTouchMove = this.onTouchMove.bind(this);
    this.onTouchEnd = this.onTouchEnd.bind(this);
  }
  getPosition() {
    const x = this.target.x + this.radius * Math.sin(this.beta) * Math.sin(this.alpha);
    const y = this.target.y + this.radius * Math.cos(this.beta);
    const z = this.target.z + this.radius * Math.sin(this.beta) * Math.cos(this.alpha);
    return new Vec3(x, y, z);
  }
  /** Enter/leave VMD-camera drive. Backs up the orbit fov on enter, restores it on leave
   *  (the VMD camera animates fov, so orbit's value would otherwise be clobbered). */
  setVmdDriven(enabled) {
    if (enabled === this.vmdDriven)
      return;
    if (enabled)
      this._savedFov = this.fov;
    else
      this.fov = this._savedFov;
    this.vmdDriven = enabled;
  }
  /** Feed the next sampled MMD camera pose (engine calls this each frame while driving). */
  setVmdPose(pose) {
    this._vmdTarget.set(pose.target);
    this._vmdRotation.set(pose.rotation);
    this._vmdDistance = pose.distance;
    this.fov = pose.fov;
  }
  // MMD camera: look at `target` from `distance` back, oriented by the euler rotation.
  // forward = q·(0,0,1) (LH), up = q·(0,1,0) — read as columns 2 and 1 of the rot matrix.
  // eye = target + forward·distance (distance is negative in VMD, so eye sits behind).
  // Euler is NEGATED on all three axes: babylon-mmd builds the shot with
  // RotationYawPitchRoll(-ry, -rx, -rz), and our fromEuler(rx,ry,rz) equals
  // RotationYawPitchRoll(ry,rx,rz) — so the MMD-authentic rotation is fromEuler(-r).
  //
  // Leaves the rotation matrix in `_quatScratch`; getViewMatrix reads its up vector.
  vmdEye() {
    const r = this._vmdRotation;
    const q = Quat.fromEuler(-r.x, -r.y, -r.z);
    Mat4.fromQuatInto(q.x, q.y, q.z, q.w, this._quatScratch, 0);
    const s = this._quatScratch;
    const t = this._vmdTarget;
    const d = this._vmdDistance;
    return new Vec3(t.x + s[8] * d, t.y + s[9] * d, t.z + s[10] * d);
  }
  /**
   * Where the shot is actually taken from: the VMD eye while a camera VMD drives, the
   * orbit position otherwise.
   *
   * `getPosition()` deliberately stays orbit-only — pan, zoom and framing reason in the
   * spherical coordinates a camera VMD never touches. Anything asking "where is the
   * viewer" wants THIS. Feeding the orbit position to the shader's `camera.viewPos`
   * while rendering from the VMD camera left every view-dependent term — specular, rim,
   * fresnel, sphere maps, the eye visibility gate — evaluated from a camera that was not
   * the one taking the picture, with the error depending on wherever the orbit happened
   * to be left.
   */
  getEyePosition() {
    return this.vmdDriven ? this.vmdEye() : this.getPosition();
  }
  getViewMatrix() {
    if (this.vmdDriven) {
      const eye2 = this.vmdEye();
      const s = this._quatScratch;
      const o = this._viewMat.values;
      o[0] = s[0];
      o[1] = s[4];
      o[2] = s[8];
      o[3] = 0;
      o[4] = s[1];
      o[5] = s[5];
      o[6] = s[9];
      o[7] = 0;
      o[8] = s[2];
      o[9] = s[6];
      o[10] = s[10];
      o[11] = 0;
      o[12] = -(s[0] * eye2.x + s[1] * eye2.y + s[2] * eye2.z);
      o[13] = -(s[4] * eye2.x + s[5] * eye2.y + s[6] * eye2.z);
      o[14] = -(s[8] * eye2.x + s[9] * eye2.y + s[10] * eye2.z);
      o[15] = 1;
      return this._viewMat;
    }
    const eye = this.getPosition();
    const t = this.target;
    Mat4.lookAtInto(this._viewMat.values, eye.x, eye.y, eye.z, t.x, t.y, t.z, 0, 1, 0);
    return this._viewMat;
  }
  // Get camera's right and up vectors for panning
  // Uses a more robust calculation similar to BabylonJS
  getCameraVectors() {
    const eye = this.getPosition();
    const forward = this.target.subtract(eye);
    const forwardLen = forward.length();
    if (forwardLen < 1e-4) {
      return { right: new Vec3(1, 0, 0), up: new Vec3(0, 1, 0) };
    }
    const forwardNorm = forward.scale(1 / forwardLen);
    const worldUp = new Vec3(0, 1, 0);
    let right = worldUp.cross(forwardNorm);
    const rightLen = right.length();
    if (rightLen < 1e-4) {
      right = new Vec3(1, 0, 0);
    } else {
      right = right.scale(1 / rightLen);
    }
    let up = forwardNorm.cross(right);
    const upLen = up.length();
    if (upLen < 1e-4) {
      up = new Vec3(0, 1, 0);
    } else {
      up = up.scale(1 / upLen);
    }
    return { right, up };
  }
  // Pan the camera target based on mouse movement
  // Uses screen-space to world-space translation similar to BabylonJS
  panCamera(deltaX, deltaY) {
    const { right, up } = this.getCameraVectors();
    const panDistance = this.radius * this.panSensitivity;
    const panRight = right.scale(-deltaX * panDistance);
    const panUp = up.scale(deltaY * panDistance);
    this.target = this.target.add(panRight).add(panUp);
  }
  /** Far plane grows with zoom-out so big floors / distant geometry stay visible */
  updateFarFromRadius() {
    const margin = 600;
    this.far = Math.min(FAR_CAP, Math.max(FAR_MIN, this.radius * 12 + margin));
  }
  getProjectionMatrix() {
    this.updateFarFromRadius();
    Mat4.perspectiveInto(this._projMat.values, this.fov, this.aspect, this.near, this.far);
    return this._projMat;
  }
  attachControl(canvas2) {
    this.canvas = canvas2;
    this.canvas.addEventListener("mousedown", this.onMouseDown);
    window.addEventListener("mousemove", this.onMouseMove);
    window.addEventListener("mouseup", this.onMouseUp);
    this.canvas.addEventListener("wheel", this.onWheel, { passive: false });
    this.canvas.addEventListener("contextmenu", this.onContextMenu);
    this.canvas.addEventListener("touchstart", this.onTouchStart, { passive: false });
    window.addEventListener("touchmove", this.onTouchMove, { passive: false });
    window.addEventListener("touchend", this.onTouchEnd);
  }
  detachControl() {
    if (!this.canvas)
      return;
    this.canvas.removeEventListener("mousedown", this.onMouseDown);
    window.removeEventListener("mousemove", this.onMouseMove);
    window.removeEventListener("mouseup", this.onMouseUp);
    this.canvas.removeEventListener("wheel", this.onWheel);
    this.canvas.removeEventListener("contextmenu", this.onContextMenu);
    this.canvas.removeEventListener("touchstart", this.onTouchStart);
    window.removeEventListener("touchmove", this.onTouchMove);
    window.removeEventListener("touchend", this.onTouchEnd);
    this.canvas = null;
  }
  setInputLocked(locked) {
    this.inputLocked = locked;
    if (locked) {
      this.isDragging = false;
      this.isPinching = false;
      this.touchIdentifier = null;
    }
  }
  onMouseDown(e) {
    if (this.inputLocked)
      return;
    this.isDragging = true;
    this.mouseButton = e.button;
    this.lastMousePos = { x: e.clientX, y: e.clientY };
  }
  onMouseMove(e) {
    if (this.inputLocked || this.vmdDriven)
      return;
    if (!this.isDragging)
      return;
    const deltaX = e.clientX - this.lastMousePos.x;
    const deltaY = e.clientY - this.lastMousePos.y;
    if (this.mouseButton === 2) {
      this.panCamera(deltaX, deltaY);
    } else {
      this.alpha += deltaX * this.angularSensitivity;
      this.beta -= deltaY * this.angularSensitivity;
      this.beta = Math.max(this.lowerBetaLimit, Math.min(this.upperBetaLimit, this.beta));
    }
    this.lastMousePos = { x: e.clientX, y: e.clientY };
  }
  onMouseUp() {
    this.isDragging = false;
    this.mouseButton = null;
  }
  onWheel(e) {
    e.preventDefault();
    if (this.vmdDriven)
      return;
    this.radius += e.deltaY * this.wheelPrecision;
    this.radius = Math.max(this.minZ, Math.min(this.maxZ, this.radius));
    this.updateFarFromRadius();
  }
  onContextMenu(e) {
    e.preventDefault();
  }
  onTouchStart(e) {
    if (this.inputLocked)
      return;
    e.preventDefault();
    if (e.touches.length === 1) {
      const touch = e.touches[0];
      this.isDragging = true;
      this.isPinching = false;
      this.touchIdentifier = touch.identifier;
      this.lastTouchPos = { x: touch.clientX, y: touch.clientY };
    } else if (e.touches.length === 2) {
      this.isDragging = false;
      this.isPinching = true;
      const touch1 = e.touches[0];
      const touch2 = e.touches[1];
      const dx = touch2.clientX - touch1.clientX;
      const dy = touch2.clientY - touch1.clientY;
      this.lastPinchDistance = Math.sqrt(dx * dx + dy * dy);
      this.initialPinchDistance = this.lastPinchDistance;
      this.lastPinchMidpoint = {
        x: (touch1.clientX + touch2.clientX) / 2,
        y: (touch1.clientY + touch2.clientY) / 2
      };
    }
  }
  onTouchMove(e) {
    if (this.inputLocked)
      return;
    if (!this.isDragging && !this.isPinching)
      return;
    e.preventDefault();
    if (this.vmdDriven)
      return;
    if (this.isPinching && e.touches.length === 2) {
      const touch1 = e.touches[0];
      const touch2 = e.touches[1];
      const dx = touch2.clientX - touch1.clientX;
      const dy = touch2.clientY - touch1.clientY;
      const distance = Math.sqrt(dx * dx + dy * dy);
      const currentMidpoint = {
        x: (touch1.clientX + touch2.clientX) / 2,
        y: (touch1.clientY + touch2.clientY) / 2
      };
      const distanceDelta = Math.abs(distance - this.lastPinchDistance);
      const midpointDeltaX = currentMidpoint.x - this.lastPinchMidpoint.x;
      const midpointDeltaY = currentMidpoint.y - this.lastPinchMidpoint.y;
      const midpointDelta = Math.sqrt(midpointDeltaX * midpointDeltaX + midpointDeltaY * midpointDeltaY);
      const distanceChangeRatio = distanceDelta / Math.max(this.initialPinchDistance, 10);
      const ZOOM_THRESHOLD = 0.03;
      const PAN_THRESHOLD = 2;
      const isZoomGesture = distanceChangeRatio > ZOOM_THRESHOLD;
      const isPanGesture = midpointDelta > PAN_THRESHOLD && distanceChangeRatio < ZOOM_THRESHOLD * 2;
      if (isZoomGesture) {
        const delta = this.lastPinchDistance - distance;
        this.radius += delta * this.pinchPrecision;
        this.radius = Math.max(this.minZ, Math.min(this.maxZ, this.radius));
        this.updateFarFromRadius();
      }
      if (isPanGesture) {
        this.panCamera(midpointDeltaX, midpointDeltaY);
      }
      this.lastPinchDistance = distance;
      this.lastPinchMidpoint = currentMidpoint;
    } else if (this.isDragging && this.touchIdentifier !== null) {
      let touch = null;
      for (let i = 0; i < e.touches.length; i++) {
        if (e.touches[i].identifier === this.touchIdentifier) {
          touch = e.touches[i];
          break;
        }
      }
      if (!touch)
        return;
      const deltaX = touch.clientX - this.lastTouchPos.x;
      const deltaY = touch.clientY - this.lastTouchPos.y;
      this.alpha += deltaX * this.angularSensitivity;
      this.beta -= deltaY * this.angularSensitivity;
      this.beta = Math.max(this.lowerBetaLimit, Math.min(this.upperBetaLimit, this.beta));
      this.lastTouchPos = { x: touch.clientX, y: touch.clientY };
    }
  }
  onTouchEnd(e) {
    if (e.touches.length === 0) {
      this.isDragging = false;
      this.isPinching = false;
      this.touchIdentifier = null;
      this.initialPinchDistance = 0;
    } else if (e.touches.length === 1 && this.isPinching) {
      const touch = e.touches[0];
      this.isPinching = false;
      this.isDragging = true;
      this.touchIdentifier = touch.identifier;
      this.lastTouchPos = { x: touch.clientX, y: touch.clientY };
      this.initialPinchDistance = 0;
    } else if (this.touchIdentifier !== null) {
      let touchStillActive = false;
      for (let i = 0; i < e.touches.length; i++) {
        if (e.touches[i].identifier === this.touchIdentifier) {
          touchStillActive = true;
          break;
        }
      }
      if (!touchStillActive) {
        this.isDragging = false;
        this.touchIdentifier = null;
      }
    }
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/morph.js
var MORPH_COMPUTE_WGSL = (
  /* wgsl */
  `
struct Params { vertexCount: u32 };

@group(0) @binding(0) var<storage, read> basePos: array<f32>;      // vertexCount * 3
@group(0) @binding(1) var<storage, read> rowStart: array<u32>;     // vertexCount + 1
@group(0) @binding(2) var<storage, read> colMorph: array<u32>;     // entryCount
@group(0) @binding(3) var<storage, read> colOffset: array<f32>;    // entryCount * 3
@group(0) @binding(4) var<storage, read> weights: array<f32>;      // morphCount (effective)
@group(0) @binding(5) var<storage, read_write> vtx: array<f32>;    // vertexCount * 8
@group(0) @binding(6) var<uniform> params: Params;

@compute @workgroup_size(64)
fn cs(@builtin(global_invocation_id) gid: vec3<u32>) {
  let v = gid.x;
  if (v >= params.vertexCount) { return; }

  let b3 = v * 3u;
  var px = basePos[b3];
  var py = basePos[b3 + 1u];
  var pz = basePos[b3 + 2u];

  let s = rowStart[v];
  let e = rowStart[v + 1u];
  for (var i = s; i < e; i = i + 1u) {
    let w = weights[colMorph[i]];
    if (w != 0.0) {
      let o3 = i * 3u;
      px = px + w * colOffset[o3];
      py = py + w * colOffset[o3 + 1u];
      pz = pz + w * colOffset[o3 + 2u];
    }
  }

  let vo = v * 8u; // VERTEX_STRIDE \u2014 write only the position slots
  vtx[vo] = px;
  vtx[vo + 1u] = py;
  vtx[vo + 2u] = pz;
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/tga-loader.js
var TgaType;
(function(TgaType2) {
  TgaType2[TgaType2["ColorMapped"] = 1] = "ColorMapped";
  TgaType2[TgaType2["TrueColor"] = 2] = "TrueColor";
  TgaType2[TgaType2["Grayscale"] = 3] = "Grayscale";
  TgaType2[TgaType2["RleColorMapped"] = 9] = "RleColorMapped";
  TgaType2[TgaType2["RleTrueColor"] = 10] = "RleTrueColor";
  TgaType2[TgaType2["RleGrayscale"] = 11] = "RleGrayscale";
})(TgaType || (TgaType = {}));
function decodeTga(buffer) {
  const bytes = new Uint8Array(buffer);
  const view = new DataView(buffer);
  if (bytes.length < 18)
    throw new Error("TGA too small for header");
  const idLength = view.getUint8(0);
  const colorMapType = view.getUint8(1);
  const imageType = view.getUint8(2);
  const cmapLength = view.getUint16(5, true);
  const cmapEntryBits = view.getUint8(7);
  const width = view.getUint16(12, true);
  const height = view.getUint16(14, true);
  const pixelDepth = view.getUint8(16);
  const descriptor = view.getUint8(17);
  if (width <= 0 || height <= 0)
    throw new Error(`TGA bad dimensions ${width}x${height}`);
  const rle = imageType === TgaType.RleColorMapped || imageType === TgaType.RleTrueColor || imageType === TgaType.RleGrayscale;
  const colorMapped = imageType === TgaType.ColorMapped || imageType === TgaType.RleColorMapped;
  const grayscale = imageType === TgaType.Grayscale || imageType === TgaType.RleGrayscale;
  const trueColor = imageType === TgaType.TrueColor || imageType === TgaType.RleTrueColor;
  if (!colorMapped && !grayscale && !trueColor)
    throw new Error(`TGA unsupported image type ${imageType}`);
  let offset = 18 + idLength;
  let colorMap = null;
  if (colorMapType === 1) {
    const entryBytes = Math.ceil(cmapEntryBits / 8);
    colorMap = new Uint8Array(cmapLength * 4);
    for (let i = 0; i < cmapLength; i++) {
      const [r, g, b, a] = unpackColor(bytes, offset + i * entryBytes, cmapEntryBits);
      colorMap.set([r, g, b, a], i * 4);
    }
    offset += cmapLength * entryBytes;
  } else if (colorMapped) {
    throw new Error("TGA color-mapped image without a color map");
  }
  const elemBits = colorMapped ? pixelDepth : pixelDepth;
  const elemBytes = Math.ceil(elemBits / 8);
  const pixelCount = width * height;
  const elements = new Uint8Array(pixelCount * elemBytes);
  if (rle) {
    let out = 0;
    let src = offset;
    while (out < elements.length) {
      if (src >= bytes.length)
        throw new Error("TGA RLE stream truncated");
      const packet = bytes[src++];
      const count = (packet & 127) + 1;
      if (packet & 128) {
        if (src + elemBytes > bytes.length)
          throw new Error("TGA RLE packet truncated");
        for (let i = 0; i < count && out < elements.length; i++) {
          elements.set(bytes.subarray(src, src + elemBytes), out);
          out += elemBytes;
        }
        src += elemBytes;
      } else {
        const span = count * elemBytes;
        if (src + span > bytes.length)
          throw new Error("TGA raw packet truncated");
        elements.set(bytes.subarray(src, src + span), out);
        out += span;
        src += span;
      }
    }
  } else {
    const span = pixelCount * elemBytes;
    if (offset + span > bytes.length)
      throw new Error("TGA pixel data truncated");
    elements.set(bytes.subarray(offset, offset + span), 0);
  }
  const linear = new Uint8Array(pixelCount * 4);
  for (let p = 0; p < pixelCount; p++) {
    let rgba2;
    if (colorMapped) {
      const index = elements[p];
      const c = index * 4;
      rgba2 = colorMap ? [colorMap[c], colorMap[c + 1], colorMap[c + 2], colorMap[c + 3]] : [0, 0, 0, 255];
    } else if (grayscale) {
      const g = elements[p * elemBytes];
      rgba2 = [g, g, g, 255];
    } else {
      rgba2 = unpackColor(elements, p * elemBytes, pixelDepth);
    }
    linear.set(rgba2, p * 4);
  }
  const flipY = (descriptor & 32) === 0;
  const flipX = (descriptor & 16) !== 0;
  if (!flipX && !flipY)
    return { width, height, rgba: linear };
  const rgba = new Uint8Array(pixelCount * 4);
  for (let y = 0; y < height; y++) {
    const sy = flipY ? height - 1 - y : y;
    for (let x = 0; x < width; x++) {
      const sx = flipX ? width - 1 - x : x;
      const src = (sy * width + sx) * 4;
      const dst = (y * width + x) * 4;
      rgba[dst] = linear[src];
      rgba[dst + 1] = linear[src + 1];
      rgba[dst + 2] = linear[src + 2];
      rgba[dst + 3] = linear[src + 3];
    }
  }
  return { width, height, rgba };
}
function unpackColor(src, o, bits) {
  if (bits === 32)
    return [src[o + 2], src[o + 1], src[o], src[o + 3]];
  if (bits === 24)
    return [src[o + 2], src[o + 1], src[o], 255];
  if (bits === 16 || bits === 15) {
    const val = src[o] | src[o + 1] << 8;
    const r = (val >> 10 & 31) * 255;
    const g = (val >> 5 & 31) * 255;
    const b = (val & 31) * 255;
    return [Math.round(r / 31), Math.round(g / 31), Math.round(b / 31), 255];
  }
  throw new Error(`TGA unsupported pixel depth ${bits}`);
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/vmd-loader.js
var VMDLoader = class _VMDLoader {
  constructor(buffer) {
    this.offset = 0;
    this.view = new DataView(buffer);
    try {
      this.decoder = new TextDecoder("shift-jis");
    } catch {
      this.decoder = new TextDecoder("utf-8");
    }
  }
  static async load(url) {
    const loader = new _VMDLoader(await fetch(url).then((r) => r.arrayBuffer()));
    return loader.parse();
  }
  static loadFromBuffer(buffer) {
    const loader = new _VMDLoader(buffer);
    return loader.parse();
  }
  /** Parse only the camera track (a dedicated camera VMD, or the camera block of any VMD).
   *  Returns [] if the file has no camera block (motion-only VMDs end after the morph block). */
  static async loadCamera(url) {
    const loader = new _VMDLoader(await fetch(url).then((r) => r.arrayBuffer()));
    return loader.parseCamera();
  }
  static loadCameraFromBuffer(buffer) {
    return new _VMDLoader(buffer).parseCamera();
  }
  // Seek past the bone + morph blocks (fixed record sizes) to the camera block, then read it.
  // bone frame = 111 B (15 name + 4 frame + 12 pos + 16 rot + 64 interp); morph = 23 B
  // (15 name + 4 frame + 4 weight); camera = 61 B.
  parseCamera() {
    this.offset = 0;
    const header = this.getString(30);
    if (!header.startsWith("Vocaloid Motion Data"))
      throw new Error("Invalid VMD file header");
    this.skip(20);
    const boneCount = this.getUint32();
    this.skip(boneCount * 111);
    const morphCount = this.getUint32();
    this.skip(morphCount * 23);
    if (this.offset + 4 > this.view.buffer.byteLength)
      return [];
    const cameraCount = this.getUint32();
    const frames = [];
    for (let i = 0; i < cameraCount; i++) {
      const frame = this.getUint32();
      const distance = this.getFloat32();
      const target = new Vec3(this.getFloat32(), this.getFloat32(), this.getFloat32());
      const rotation = new Vec3(this.getFloat32(), this.getFloat32(), this.getFloat32());
      const interpolation = new Uint8Array(24);
      for (let j = 0; j < 24; j++)
        interpolation[j] = this.getUint8();
      const fov = this.getUint32();
      this.skip(1);
      frames.push({ frame, distance, target, rotation, fov, interpolation });
    }
    frames.sort((a, b) => a.frame - b.frame);
    return frames;
  }
  static loadIkFromBuffer(buffer) {
    return new _VMDLoader(buffer).parseIk();
  }
  /**
   * The IK/display block, at the very end of the file.
   *
   * MMD writes it after camera, light and self-shadow, and a motion-only VMD
   * often stops before any of them — so every block is bounds-checked and a
   * short file simply reports no IK data rather than throwing. Record sizes:
   * bone 111 B, morph 23 B, camera 61 B, light 28 B, self-shadow 9 B.
   */
  parseIk() {
    this.offset = 0;
    const header = this.getString(30);
    if (!header.startsWith("Vocaloid Motion Data"))
      throw new Error("Invalid VMD file header");
    this.skip(20);
    const end = this.view.buffer.byteLength;
    const seek = (size) => {
      if (this.offset + 4 > end)
        return false;
      this.skip(this.getUint32() * size);
      return this.offset <= end;
    };
    if (!seek(111) || !seek(23) || !seek(61) || !seek(28) || !seek(9))
      return [];
    if (this.offset + 4 > end)
      return [];
    const count = this.getUint32();
    const frames = [];
    for (let i = 0; i < count && this.offset + 9 <= end; i++) {
      const frame = this.getUint32();
      const visible = this.getUint8() !== 0;
      const ikCount = this.getUint32();
      const states = [];
      for (let j = 0; j < ikCount && this.offset + 21 <= end; j++) {
        states.push({ boneName: this.getShiftJisName(20), enabled: this.getUint8() !== 0 });
      }
      frames.push({ frame, visible, states });
    }
    frames.sort((a, b) => a.frame - b.frame);
    return frames;
  }
  parse() {
    const header = this.getString(30);
    if (!header.startsWith("Vocaloid Motion Data")) {
      throw new Error("Invalid VMD file header");
    }
    this.skip(20);
    const boneFrameCount = this.getUint32();
    const allBoneFrames = [];
    for (let i = 0; i < boneFrameCount; i++) {
      const boneFrame = this.readBoneFrame();
      const FRAME_RATE = 30;
      const time = boneFrame.frame / FRAME_RATE;
      allBoneFrames.push({ time, boneFrame });
    }
    const morphFrameCount = this.getUint32();
    const allMorphFrames = [];
    for (let i = 0; i < morphFrameCount; i++) {
      const morphFrame = this.readMorphFrame();
      const FRAME_RATE = 30;
      const time = morphFrame.frame / FRAME_RATE;
      allMorphFrames.push({ time, morphFrame });
    }
    const allFrames = [];
    for (const { time, boneFrame } of allBoneFrames) {
      allFrames.push({ time, boneFrame });
    }
    for (const { time, morphFrame } of allMorphFrames) {
      allFrames.push({ time, morphFrame });
    }
    allFrames.sort((a, b) => a.time - b.time);
    const keyFrames = [];
    let currentTime = -1;
    let currentBoneFrames = [];
    let currentMorphFrames = [];
    for (const frame of allFrames) {
      if (Math.abs(frame.time - currentTime) > 1e-3) {
        if (currentBoneFrames.length > 0 || currentMorphFrames.length > 0) {
          keyFrames.push({
            time: currentTime,
            boneFrames: currentBoneFrames,
            morphFrames: currentMorphFrames
          });
        }
        currentTime = frame.time;
        currentBoneFrames = frame.boneFrame ? [frame.boneFrame] : [];
        currentMorphFrames = frame.morphFrame ? [frame.morphFrame] : [];
      } else {
        if (frame.boneFrame) {
          currentBoneFrames.push(frame.boneFrame);
        }
        if (frame.morphFrame) {
          currentMorphFrames.push(frame.morphFrame);
        }
      }
    }
    if (currentBoneFrames.length > 0 || currentMorphFrames.length > 0) {
      keyFrames.push({
        time: currentTime,
        boneFrames: currentBoneFrames,
        morphFrames: currentMorphFrames
      });
    }
    return keyFrames;
  }
  readBoneFrame() {
    const nameBuffer = new Uint8Array(this.view.buffer, this.offset, 15);
    this.offset += 15;
    let nameLength = 15;
    for (let i = 0; i < 15; i++) {
      if (nameBuffer[i] === 0) {
        nameLength = i;
        break;
      }
    }
    let boneName;
    try {
      const nameSlice = nameBuffer.slice(0, nameLength);
      boneName = this.decoder.decode(nameSlice);
    } catch {
      boneName = String.fromCharCode(...nameBuffer.slice(0, nameLength));
    }
    const frame = this.getUint32();
    const posX = this.getFloat32();
    const posY = this.getFloat32();
    const posZ = this.getFloat32();
    const translation = new Vec3(posX, posY, posZ);
    const rotX = this.getFloat32();
    const rotY = this.getFloat32();
    const rotZ = this.getFloat32();
    const rotW = this.getFloat32();
    const rotation = new Quat(rotX, rotY, rotZ, rotW);
    const interpolation = new Uint8Array(64);
    for (let i = 0; i < 64; i++) {
      interpolation[i] = this.getUint8();
    }
    return {
      boneName,
      frame,
      rotation,
      translation,
      interpolation
    };
  }
  readMorphFrame() {
    const nameBuffer = new Uint8Array(this.view.buffer, this.offset, 15);
    this.offset += 15;
    let nameLength = 15;
    for (let i = 0; i < 15; i++) {
      if (nameBuffer[i] === 0) {
        nameLength = i;
        break;
      }
    }
    let morphName;
    try {
      const nameSlice = nameBuffer.slice(0, nameLength);
      morphName = this.decoder.decode(nameSlice);
    } catch {
      morphName = String.fromCharCode(...nameBuffer.slice(0, nameLength));
    }
    const frame = this.getUint32();
    const weight = this.getFloat32();
    return {
      morphName,
      frame,
      weight
    };
  }
  getUint8() {
    if (this.offset + 1 > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + 1 exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    const v = this.view.getUint8(this.offset);
    this.offset += 1;
    return v;
  }
  getUint32() {
    if (this.offset + 4 > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + 4 exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    const v = this.view.getUint32(this.offset, true);
    this.offset += 4;
    return v;
  }
  getFloat32() {
    if (this.offset + 4 > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + 4 exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    const v = this.view.getFloat32(this.offset, true);
    this.offset += 4;
    return v;
  }
  /** A fixed-width, NUL-padded Shift-JIS name — the form every VMD name takes. */
  getShiftJisName(len) {
    const bytes = new Uint8Array(this.view.buffer, this.offset, len);
    this.offset += len;
    let end = bytes.indexOf(0);
    if (end < 0)
      end = len;
    const slice = bytes.slice(0, end);
    try {
      return this.decoder.decode(slice);
    } catch {
      return String.fromCharCode(...slice);
    }
  }
  getString(len) {
    const bytes = new Uint8Array(this.view.buffer, this.offset, len);
    this.offset += len;
    return String.fromCharCode(...bytes);
  }
  skip(bytes) {
    if (this.offset + bytes > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + ${bytes} exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    this.offset += bytes;
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/animation.js
var FPS = 30;
var AnimationState = class {
  constructor() {
    this.animations = /* @__PURE__ */ new Map();
    this.currentAnimationName = null;
    this.currentFrame = 0;
    this.currentPriority = 0;
    this.currentLoop = false;
    this.isPlaying = false;
    this.isPaused = false;
    this.nextAnimation = null;
    this.onEnd = null;
  }
  loadAnimation(name, clip) {
    this.animations.set(name, {
      boneTracks: clip.boneTracks,
      morphTracks: clip.morphTracks,
      ikTracks: clip.ikTracks,
      frameCount: clip.frameCount
    });
  }
  removeAnimation(name) {
    this.animations.delete(name);
    if (this.currentAnimationName === name) {
      this.currentAnimationName = null;
      this.currentFrame = 0;
      this.currentPriority = 0;
      this.currentLoop = false;
      this.isPlaying = false;
      this.nextAnimation = this.nextAnimation?.name === name ? null : this.nextAnimation;
    } else if (this.nextAnimation?.name === name) {
      this.nextAnimation = null;
    }
  }
  play(name, options) {
    if (name === void 0) {
      if (this.currentAnimationName && this.animations.has(this.currentAnimationName)) {
        this.isPaused = false;
        this.isPlaying = true;
      }
      return;
    }
    if (!this.animations.has(name))
      return false;
    const priority = options?.priority ?? 0;
    const loop = options?.loop ?? false;
    if (this.currentAnimationName === name) {
      this.currentFrame = 0;
      this.currentPriority = priority;
      this.currentLoop = loop;
      this.isPlaying = true;
      this.isPaused = false;
      return true;
    }
    if (this.isPlaying && !this.isPaused) {
      if (priority > this.currentPriority) {
        this.currentAnimationName = name;
        this.currentFrame = 0;
        this.currentPriority = priority;
        this.currentLoop = loop;
        this.isPlaying = true;
        this.isPaused = false;
        this.nextAnimation = null;
        return true;
      }
      this.nextAnimation = { name, priority, loop };
      return true;
    }
    this.currentAnimationName = name;
    this.currentFrame = 0;
    this.currentPriority = priority;
    this.currentLoop = loop;
    this.isPlaying = true;
    this.isPaused = false;
    this.nextAnimation = null;
    return true;
  }
  /** Make `name` current at frame 0 and play it, bypassing priority arbitration.
   *  Used by crossfadeTo, which owns the transition and must not be queued behind
   *  the clip it is fading away from. */
  forcePlay(name, loop) {
    if (!this.animations.has(name))
      return false;
    this.currentAnimationName = name;
    this.currentFrame = 0;
    this.currentPriority = 0;
    this.currentLoop = loop;
    this.isPlaying = true;
    this.isPaused = false;
    this.nextAnimation = null;
    return true;
  }
  update(deltaTime) {
    if (!this.isPlaying || this.isPaused || this.currentAnimationName === null) {
      return { ended: false, animationName: this.currentAnimationName };
    }
    const clip = this.animations.get(this.currentAnimationName);
    if (!clip)
      return { ended: false, animationName: this.currentAnimationName };
    const frameCount = clip.frameCount;
    if (frameCount <= 0 || !Number.isFinite(frameCount)) {
      return { ended: false, animationName: this.currentAnimationName };
    }
    this.currentFrame += deltaTime * FPS;
    if (this.currentFrame >= frameCount) {
      if (this.currentLoop) {
        while (this.currentFrame >= frameCount) {
          this.currentFrame -= frameCount;
        }
        return { ended: false, animationName: this.currentAnimationName };
      }
      this.currentFrame = frameCount;
      const finishedName = this.currentAnimationName;
      this.onEnd?.(finishedName);
      if (this.nextAnimation !== null) {
        const next = this.nextAnimation;
        this.nextAnimation = null;
        this.currentAnimationName = next.name;
        this.currentFrame = 0;
        this.currentPriority = next.priority;
        this.currentLoop = next.loop;
        this.isPlaying = true;
        this.isPaused = false;
        return { ended: true, animationName: finishedName };
      }
      this.isPlaying = false;
      return { ended: true, animationName: finishedName };
    }
    return { ended: false, animationName: this.currentAnimationName };
  }
  pause() {
    this.isPaused = true;
  }
  stop() {
    this.isPlaying = false;
    this.isPaused = false;
    this.currentFrame = 0;
    this.currentPriority = 0;
    this.currentLoop = false;
    this.nextAnimation = null;
  }
  /** stop() + deactivate the clip entirely. stop() deliberately keeps the clip
   *  current (transport re-play resumes it); clear() forgets it, so the pose
   *  stops being re-applied each frame and bone/morph resets actually show. */
  clear() {
    this.stop();
    this.currentAnimationName = null;
  }
  // Seek by absolute timeline seconds, not frame index.
  seek(seconds) {
    const clip = this.getCurrentClip();
    if (!clip || clip.frameCount <= 0 || !Number.isFinite(clip.frameCount))
      return;
    const targetFrame = seconds * FPS;
    this.currentFrame = Math.max(0, Math.min(targetFrame, clip.frameCount));
  }
  getCurrentClip() {
    return this.currentAnimationName !== null ? this.animations.get(this.currentAnimationName) ?? null : null;
  }
  getAnimationClip(name) {
    return this.animations.get(name) ?? null;
  }
  getCurrentAnimation() {
    return this.currentAnimationName;
  }
  getCurrentTime() {
    const clip = this.getCurrentClip();
    if (!clip)
      return 0;
    return this.currentFrame / FPS;
  }
  getCurrentFrame() {
    return this.currentFrame;
  }
  /** Clip length in seconds (`frameCount / FPS`). */
  getDuration() {
    const clip = this.getCurrentClip();
    if (!clip || clip.frameCount <= 0 || !Number.isFinite(clip.frameCount))
      return 0;
    return clip.frameCount / FPS;
  }
  getProgress() {
    const clip = this.getCurrentClip();
    const duration = clip && clip.frameCount > 0 ? clip.frameCount / FPS : 0;
    const current = clip ? this.currentFrame / FPS : 0;
    const percentage = duration > 0 ? current / duration * 100 : 0;
    return {
      animationName: this.currentAnimationName,
      current,
      duration,
      percentage,
      looping: this.currentLoop,
      playing: this.isPlaying && !this.isPaused,
      paused: this.isPaused
    };
  }
  getAnimationNames() {
    return Array.from(this.animations.keys());
  }
  hasAnimation(name) {
    return this.animations.has(name);
  }
  show(name) {
    if (!this.animations.has(name))
      return;
    this.currentAnimationName = name;
    this.currentFrame = 0;
    this.currentPriority = 0;
    this.currentLoop = false;
    this.isPlaying = false;
    this.isPaused = false;
    this.nextAnimation = null;
  }
  setOnEnd(callback) {
    this.onEnd = callback;
  }
  getPlaying() {
    return this.isPlaying;
  }
  getPaused() {
    return this.isPaused;
  }
};
function bezierInterpolate(x1, x2, y1, y2, t) {
  t = Math.max(0, Math.min(1, t));
  let start = 0;
  let end = 1;
  let mid = 0.5;
  for (let i = 0; i < 15; i++) {
    const x = 3 * (1 - mid) * (1 - mid) * mid * x1 + 3 * (1 - mid) * mid * mid * x2 + mid * mid * mid;
    if (Math.abs(x - t) < 1e-4) {
      break;
    }
    if (x < t) {
      start = mid;
    } else {
      end = mid;
    }
    mid = (start + end) / 2;
  }
  const y = 3 * (1 - mid) * (1 - mid) * mid * y1 + 3 * (1 - mid) * mid * mid * y2 + mid * mid * mid;
  return y;
}
var INV_127 = 1 / 127;
function rawInterpolationToBoneInterpolation(raw) {
  return {
    rotation: [
      { x: raw[0], y: raw[2] },
      { x: raw[1], y: raw[3] }
    ],
    translationX: [
      { x: raw[0], y: raw[4] },
      { x: raw[8], y: raw[12] }
    ],
    translationY: [
      { x: raw[16], y: raw[20] },
      { x: raw[24], y: raw[28] }
    ],
    translationZ: [
      { x: raw[32], y: raw[36] },
      { x: raw[40], y: raw[44] }
    ]
  };
}
function interpolateControlPoints(cp, t) {
  return bezierInterpolate(cp[0].x * INV_127, cp[1].x * INV_127, cp[0].y * INV_127, cp[1].y * INV_127, t);
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/camera-animation.js
var FPS2 = 30;
var DEG2RAD = Math.PI / 180;
function bez(ip, c, t) {
  const b = c * 4;
  return bezierInterpolate(ip[b] / 127, ip[b + 1] / 127, ip[b + 2] / 127, ip[b + 3] / 127, t);
}
var lerp = (a, b, w) => a + (b - a) * w;
var CameraAnimation = class {
  constructor(frames) {
    this.frames = frames;
    this.duration = frames.length ? frames[frames.length - 1].frame / FPS2 : 0;
  }
  get frameCount() {
    return this.frames.length;
  }
  /** Sample the camera pose at time `t` (seconds). Clamps to the track ends; null if empty. */
  sample(t) {
    const frames = this.frames;
    const n = frames.length;
    if (n === 0)
      return null;
    const frame = t * FPS2;
    if (frame <= frames[0].frame)
      return this.pose(frames[0]);
    if (frame >= frames[n - 1].frame)
      return this.pose(frames[n - 1]);
    let lo = 0;
    let hi = n - 1;
    while (hi - lo > 1) {
      const mid = lo + hi >> 1;
      if (frames[mid].frame <= frame)
        lo = mid;
      else
        hi = mid;
    }
    const a = frames[lo];
    const b = frames[hi];
    const span = b.frame - a.frame;
    const localT = span > 0 ? (frame - a.frame) / span : 0;
    const ip = b.interpolation;
    return {
      target: new Vec3(lerp(a.target.x, b.target.x, bez(ip, 0, localT)), lerp(a.target.y, b.target.y, bez(ip, 1, localT)), lerp(a.target.z, b.target.z, bez(ip, 2, localT))),
      // MMD rotation animates as one channel (single bezier for all three euler components).
      rotation: (() => {
        const w = bez(ip, 3, localT);
        return new Vec3(lerp(a.rotation.x, b.rotation.x, w), lerp(a.rotation.y, b.rotation.y, w), lerp(a.rotation.z, b.rotation.z, w));
      })(),
      distance: lerp(a.distance, b.distance, bez(ip, 4, localT)),
      fov: lerp(a.fov * DEG2RAD, b.fov * DEG2RAD, bez(ip, 5, localT))
    };
  }
  pose(f) {
    return { target: f.target, rotation: f.rotation, distance: f.distance, fov: f.fov * DEG2RAD };
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/asset-reader.js
function normalizeAssetPath(p) {
  let s = p.replace(/\\/g, "/").trim();
  if (s.startsWith("./"))
    s = s.slice(2);
  return s;
}
function joinAssetPath(baseDir, relative) {
  const rel = normalizeAssetPath(relative);
  if (!rel)
    return normalizeAssetPath(baseDir);
  const base = baseDir.endsWith("/") ? baseDir.slice(0, -1) : baseDir;
  if (!base)
    return rel;
  return `${base}/${rel}`;
}
function deriveBasePathFromPmxPath(pmxPath) {
  const pathParts = pmxPath.replace(/\\/g, "/").split("/");
  pathParts.pop();
  return pathParts.join("/") + (pathParts.length > 0 ? "/" : "");
}
function createFetchAssetReader() {
  return {
    async readBinary(logicalPath) {
      const r = await fetch(logicalPath);
      if (!r.ok)
        throw new Error(`Failed to fetch ${logicalPath}: ${r.status} ${r.statusText}`);
      return r.arrayBuffer();
    }
  };
}
function createFileMapAssetReader(files) {
  return {
    async readBinary(logicalPath) {
      const key = normalizeAssetPath(logicalPath);
      let file = files.get(key);
      if (!file) {
        const lower = key.toLowerCase();
        for (const [k, f] of files) {
          if (k.toLowerCase() === lower) {
            file = f;
            break;
          }
        }
      }
      if (!file) {
        const base = key.split("/").pop().toLowerCase();
        for (const [k, f] of files) {
          if (k.split("/").pop().toLowerCase() === base) {
            file = f;
            break;
          }
        }
      }
      if (!file)
        throw new Error(`Missing file in folder: ${key}`);
      return file.arrayBuffer();
    }
  };
}
function fileListToMap(files) {
  const m = /* @__PURE__ */ new Map();
  for (const f of Array.from(files)) {
    const rel = f.webkitRelativePath || f.name;
    m.set(normalizeAssetPath(rel), f);
  }
  return m;
}
function findFirstPmxFileInList(files) {
  const list = Array.from(files).filter((f) => f.name.toLowerCase().endsWith(".pmx"));
  if (list.length === 0)
    return null;
  list.sort((a, b) => {
    const pa = a.webkitRelativePath || a.name;
    const pb = b.webkitRelativePath || b.name;
    return pa.localeCompare(pb);
  });
  return list[0] ?? null;
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/ik-solver.js
var InternalEulerRotationOrder;
(function(InternalEulerRotationOrder2) {
  InternalEulerRotationOrder2[InternalEulerRotationOrder2["YXZ"] = 0] = "YXZ";
  InternalEulerRotationOrder2[InternalEulerRotationOrder2["ZYX"] = 1] = "ZYX";
  InternalEulerRotationOrder2[InternalEulerRotationOrder2["XZY"] = 2] = "XZY";
})(InternalEulerRotationOrder || (InternalEulerRotationOrder = {}));
var InternalSolveAxis;
(function(InternalSolveAxis2) {
  InternalSolveAxis2[InternalSolveAxis2["None"] = 0] = "None";
  InternalSolveAxis2[InternalSolveAxis2["Fixed"] = 1] = "Fixed";
  InternalSolveAxis2[InternalSolveAxis2["X"] = 2] = "X";
  InternalSolveAxis2[InternalSolveAxis2["Y"] = 3] = "Y";
  InternalSolveAxis2[InternalSolveAxis2["Z"] = 4] = "Z";
})(InternalSolveAxis || (InternalSolveAxis = {}));
var IKChain = class {
  constructor(boneIndex, link) {
    this.boneIndex = boneIndex;
    if (link.hasLimit && link.minAngle && link.maxAngle) {
      const minX = Math.min(link.minAngle.x, link.maxAngle.x);
      const minY = Math.min(link.minAngle.y, link.maxAngle.y);
      const minZ = Math.min(link.minAngle.z, link.maxAngle.z);
      const maxX = Math.max(link.minAngle.x, link.maxAngle.x);
      const maxY = Math.max(link.minAngle.y, link.maxAngle.y);
      const maxZ = Math.max(link.minAngle.z, link.maxAngle.z);
      this.minimumAngle = new Vec3(minX, minY, minZ);
      this.maximumAngle = new Vec3(maxX, maxY, maxZ);
      const halfPi = Math.PI * 0.5;
      if (-halfPi < minX && maxX < halfPi) {
        this.rotationOrder = InternalEulerRotationOrder.YXZ;
      } else if (-halfPi < minY && maxY < halfPi) {
        this.rotationOrder = InternalEulerRotationOrder.ZYX;
      } else {
        this.rotationOrder = InternalEulerRotationOrder.XZY;
      }
      if (minX === 0 && maxX === 0 && minY === 0 && maxY === 0 && minZ === 0 && maxZ === 0) {
        this.solveAxis = InternalSolveAxis.Fixed;
      } else if (minY === 0 && maxY === 0 && minZ === 0 && maxZ === 0) {
        this.solveAxis = InternalSolveAxis.X;
      } else if (minX === 0 && maxX === 0 && minZ === 0 && maxZ === 0) {
        this.solveAxis = InternalSolveAxis.Y;
      } else if (minX === 0 && maxX === 0 && minY === 0 && maxY === 0) {
        this.solveAxis = InternalSolveAxis.Z;
      } else {
        this.solveAxis = InternalSolveAxis.None;
      }
    } else {
      this.minimumAngle = null;
      this.maximumAngle = null;
      this.rotationOrder = InternalEulerRotationOrder.XZY;
      this.solveAxis = InternalSolveAxis.None;
    }
  }
};
var _ikVec = [
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0),
  new Vec3(0, 0, 0)
];
var _ikQuat = [
  new Quat(0, 0, 0, 1),
  new Quat(0, 0, 0, 1),
  new Quat(0, 0, 0, 1)
];
var _ikMat = [
  new Float32Array(16),
  new Float32Array(16),
  new Float32Array(16),
  new Float32Array(16)
];
var _chainCache = /* @__PURE__ */ new WeakMap();
var IKSolverSystem = class {
  static solve(ikSolvers, bones, localRotations, localTranslations, worldMatrices, ikChainInfo, updateWorldMatrix) {
    for (const solver of ikSolvers) {
      this.solveIK(solver, bones, localRotations, localTranslations, worldMatrices, ikChainInfo, updateWorldMatrix);
    }
  }
  static solveIK(solver, bones, localRotations, localTranslations, worldMatrices, ikChainInfo, updateWorldMatrix) {
    if (solver.links.length === 0)
      return;
    const ikBoneIndex = solver.ikBoneIndex;
    const targetBoneIndex = solver.targetBoneIndex;
    for (const link of solver.links) {
      const chainInfo = ikChainInfo[link.boneIndex];
      if (chainInfo) {
        chainInfo.ikRotation.setXYZW(0, 0, 0, 1);
      }
    }
    if (this.getDistance(ikBoneIndex, targetBoneIndex, worldMatrices) < this.EPSILON)
      return;
    let chains = _chainCache.get(solver);
    if (chains === void 0) {
      chains = solver.links.map((link) => new IKChain(link.boneIndex, link));
      _chainCache.set(solver, chains);
    }
    if (updateWorldMatrix) {
      for (let i = chains.length - 1; i >= 0; i--) {
        updateWorldMatrix(chains[i].boneIndex, false);
      }
      updateWorldMatrix(targetBoneIndex, false);
    } else {
      for (let i = chains.length - 1; i >= 0; i--) {
        this.updateWorldMatrix(chains[i].boneIndex, bones, localRotations, localTranslations, worldMatrices, void 0);
      }
      this.updateWorldMatrix(targetBoneIndex, bones, localRotations, localTranslations, worldMatrices, void 0);
    }
    if (this.getDistance(ikBoneIndex, targetBoneIndex, worldMatrices) < this.EPSILON)
      return;
    const iteration = Math.min(solver.iterationCount, 256);
    const halfIteration = iteration >> 1;
    for (let i = 0; i < iteration; i++) {
      for (let chainIndex = 0; chainIndex < chains.length; chainIndex++) {
        const chain = chains[chainIndex];
        if (chain.solveAxis !== InternalSolveAxis.Fixed) {
          this.solveChain(chain, chainIndex, solver, ikBoneIndex, targetBoneIndex, bones, localRotations, localTranslations, worldMatrices, ikChainInfo, i < halfIteration, updateWorldMatrix);
        }
      }
      if (this.getDistance(ikBoneIndex, targetBoneIndex, worldMatrices) < this.EPSILON)
        break;
    }
    for (const link of solver.links) {
      const chainInfo = ikChainInfo[link.boneIndex];
      if (chainInfo?.ikRotation) {
        const localRot = localRotations[link.boneIndex];
        Quat.multiplyInto(chainInfo.ikRotation, localRot, localRot);
        localRot.normalize();
      }
    }
  }
  static solveChain(chain, chainIndex, solver, ikBoneIndex, targetBoneIndex, bones, localRotations, localTranslations, worldMatrices, ikChainInfo, useAxis, updateWorldMatrix) {
    const chainBoneIndex = chain.boneIndex;
    const chainPos = Vec3.setFromMat4Translation(worldMatrices[chainBoneIndex].values, _ikVec[0]);
    const ikPos = Vec3.setFromMat4Translation(worldMatrices[ikBoneIndex].values, _ikVec[1]);
    const targetPos = Vec3.setFromMat4Translation(worldMatrices[targetBoneIndex].values, _ikVec[2]);
    const chainTargetVec = Vec3.subtractInto(chainPos, targetPos, _ikVec[3]);
    chainTargetVec.normalize();
    const chainIkVec = Vec3.subtractInto(chainPos, ikPos, _ikVec[4]);
    chainIkVec.normalize();
    const rotAxis = Vec3.crossInto(chainTargetVec, chainIkVec, _ikVec[5]);
    if (rotAxis.length() < this.EPSILON)
      return;
    this.getParentWorldRotationMatrixInto(chainBoneIndex, bones, worldMatrices, _ikMat[0]);
    let finalAxis;
    if (chain.minimumAngle !== null && useAxis) {
      switch (chain.solveAxis) {
        case InternalSolveAxis.None: {
          if (!Mat4.inverseInto(_ikMat[0], _ikMat[1])) {
            finalAxis = rotAxis;
          } else {
            finalAxis = Vec3.transformMat4RotationInto(rotAxis, _ikMat[1], _ikVec[6]);
            finalAxis.normalize();
          }
          break;
        }
        case InternalSolveAxis.X:
        case InternalSolveAxis.Y:
        case InternalSolveAxis.Z: {
          const m = _ikMat[0];
          const axisOffset = (chain.solveAxis - InternalSolveAxis.X) * 4;
          const ax = m[axisOffset], ay = m[axisOffset + 1], az = m[axisOffset + 2];
          const dotA = rotAxis.x * ax + rotAxis.y * ay + rotAxis.z * az;
          const sign = dotA >= 0 ? 1 : -1;
          finalAxis = chain.solveAxis === InternalSolveAxis.X ? _ikVec[6].setXYZ(sign, 0, 0) : chain.solveAxis === InternalSolveAxis.Y ? _ikVec[6].setXYZ(0, sign, 0) : _ikVec[6].setXYZ(0, 0, sign);
          break;
        }
        default:
          finalAxis = rotAxis;
      }
    } else {
      if (!Mat4.inverseInto(_ikMat[0], _ikMat[1])) {
        finalAxis = rotAxis;
      } else {
        finalAxis = Vec3.transformMat4RotationInto(rotAxis, _ikMat[1], _ikVec[6]);
        finalAxis.normalize();
      }
    }
    let dotTI = chainTargetVec.dot(chainIkVec);
    dotTI = Math.max(-1, Math.min(1, dotTI));
    const angle = Math.min(solver.limitAngle * (chainIndex + 1), Math.acos(dotTI));
    const ikRotation = Quat.fromAxisAngleInto(finalAxis.x, finalAxis.y, finalAxis.z, angle, _ikQuat[0]);
    const chainInfo = ikChainInfo[chainBoneIndex];
    if (chainInfo) {
      Quat.multiplyInto(ikRotation, chainInfo.ikRotation, chainInfo.ikRotation);
      if (chain.minimumAngle && chain.maximumAngle) {
        const localRot = localRotations[chainBoneIndex];
        chainInfo.localRotation.set(localRot);
        Quat.multiplyInto(chainInfo.ikRotation, localRot, _ikQuat[1]);
        this.extractEulerAnglesInto(_ikQuat[1], chain.rotationOrder, _ikVec[7]);
        this.limitEulerAnglesInto(_ikVec[7], chain.minimumAngle, chain.maximumAngle, useAxis, _ikVec[8]);
        this.reconstructQuatFromEulerInto(_ikVec[8], chain.rotationOrder, chainInfo.ikRotation);
        _ikQuat[2].setXYZW(-localRot.x, -localRot.y, -localRot.z, localRot.w);
        Quat.multiplyInto(chainInfo.ikRotation, _ikQuat[2], chainInfo.ikRotation);
      }
    }
    if (updateWorldMatrix) {
      for (let i = chainIndex; i >= 0; i--) {
        const link = solver.links[i];
        updateWorldMatrix(link.boneIndex, true);
      }
      updateWorldMatrix(targetBoneIndex, false);
    } else {
      for (let i = chainIndex; i >= 0; i--) {
        const link = solver.links[i];
        this.updateWorldMatrix(link.boneIndex, bones, localRotations, localTranslations, worldMatrices, ikChainInfo);
      }
      this.updateWorldMatrix(ikBoneIndex, bones, localRotations, localTranslations, worldMatrices, void 0);
      this.updateWorldMatrix(targetBoneIndex, bones, localRotations, localTranslations, worldMatrices, void 0);
    }
  }
  static limitAngle(angle, min, max, useAxis) {
    if (angle < min) {
      const diff = 2 * min - angle;
      return diff <= max && useAxis ? diff : min;
    } else if (angle > max) {
      const diff = 2 * max - angle;
      return diff >= min && useAxis ? diff : max;
    } else {
      return angle;
    }
  }
  static getDistance(boneIndex1, boneIndex2, worldMatrices) {
    const m1 = worldMatrices[boneIndex1].values;
    const m2 = worldMatrices[boneIndex2].values;
    const dx = m1[12] - m2[12];
    const dy = m1[13] - m2[13];
    const dz = m1[14] - m2[14];
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  }
  static extractEulerAnglesInto(quat, order, out) {
    Mat4.fromQuatInto(quat.x, quat.y, quat.z, quat.w, _ikMat[2], 0);
    const m = _ikMat[2];
    switch (order) {
      case InternalEulerRotationOrder.YXZ: {
        let rX = Math.asin(-m[9]);
        if (Math.abs(rX) > this.THRESHOLD)
          rX = rX < 0 ? -this.THRESHOLD : this.THRESHOLD;
        let cosX = Math.cos(rX);
        if (cosX !== 0)
          cosX = 1 / cosX;
        out.x = rX;
        out.y = Math.atan2(m[8] * cosX, m[10] * cosX);
        out.z = Math.atan2(m[1] * cosX, m[5] * cosX);
        return;
      }
      case InternalEulerRotationOrder.ZYX: {
        let rY = Math.asin(-m[2]);
        if (Math.abs(rY) > this.THRESHOLD)
          rY = rY < 0 ? -this.THRESHOLD : this.THRESHOLD;
        let cosY = Math.cos(rY);
        if (cosY !== 0)
          cosY = 1 / cosY;
        out.x = Math.atan2(m[6] * cosY, m[10] * cosY);
        out.y = rY;
        out.z = Math.atan2(m[1] * cosY, m[0] * cosY);
        return;
      }
      case InternalEulerRotationOrder.XZY: {
        let rZ = Math.asin(-m[4]);
        if (Math.abs(rZ) > this.THRESHOLD)
          rZ = rZ < 0 ? -this.THRESHOLD : this.THRESHOLD;
        let cosZ = Math.cos(rZ);
        if (cosZ !== 0)
          cosZ = 1 / cosZ;
        out.x = Math.atan2(m[6] * cosZ, m[5] * cosZ);
        out.y = Math.atan2(m[8] * cosZ, m[0] * cosZ);
        out.z = rZ;
        return;
      }
    }
  }
  static limitEulerAnglesInto(euler, min, max, useAxis, out) {
    out.x = this.limitAngle(euler.x, min.x, max.x, useAxis);
    out.y = this.limitAngle(euler.y, min.y, max.y, useAxis);
    out.z = this.limitAngle(euler.z, min.z, max.z, useAxis);
  }
  static reconstructQuatFromEulerInto(euler, order, out) {
    Quat.fromEulerOrderInto(euler.x, euler.y, euler.z, this.EULER_ORDER_NAMES[order], out);
  }
  // Write parent's world rotation (translation stripped) into out Float32Array.
  static getParentWorldRotationMatrixInto(boneIndex, bones, worldMatrices, out) {
    const bone = bones[boneIndex];
    if (bone.parentIndex >= 0) {
      Mat4.copyRotationInto(worldMatrices[bone.parentIndex].values, out);
    } else {
      out[0] = 1;
      out[1] = 0;
      out[2] = 0;
      out[3] = 0;
      out[4] = 0;
      out[5] = 1;
      out[6] = 0;
      out[7] = 0;
      out[8] = 0;
      out[9] = 0;
      out[10] = 1;
      out[11] = 0;
      out[12] = 0;
      out[13] = 0;
      out[14] = 0;
      out[15] = 1;
    }
  }
  static updateWorldMatrix(boneIndex, bones, localRotations, localTranslations, worldMatrices, ikChainInfo) {
    const bone = bones[boneIndex];
    const localRot = localRotations[boneIndex];
    const localTrans = localTranslations[boneIndex];
    let fx = localRot.x, fy = localRot.y, fz = localRot.z, fw = localRot.w;
    if (ikChainInfo) {
      const chainInfo = ikChainInfo[boneIndex];
      if (chainInfo && chainInfo.ikRotation) {
        const ik = chainInfo.ikRotation;
        const nx = ik.w * fx + ik.x * fw + ik.y * fz - ik.z * fy;
        const ny = ik.w * fy - ik.x * fz + ik.y * fw + ik.z * fx;
        const nz = ik.w * fz + ik.x * fy - ik.y * fx + ik.z * fw;
        const nw = ik.w * fw - ik.x * fx - ik.y * fy - ik.z * fz;
        const len = Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
        const inv = len > 0 ? 1 / len : 0;
        fx = nx * inv;
        fy = ny * inv;
        fz = nz * inv;
        fw = nw * inv;
      }
    }
    const localMVals = _ikMat[3];
    Mat4.localTransformInto(bone.bindTranslation[0], bone.bindTranslation[1], bone.bindTranslation[2], fx, fy, fz, fw, localTrans.x, localTrans.y, localTrans.z, localMVals);
    const worldMat = worldMatrices[boneIndex];
    if (bone.parentIndex >= 0) {
      const parentMat = worldMatrices[bone.parentIndex];
      Mat4.multiplyArrays(parentMat.values, 0, localMVals, 0, worldMat.values, 0);
    } else {
      worldMat.values.set(localMVals);
    }
  }
};
IKSolverSystem.EPSILON = 1e-8;
IKSolverSystem.THRESHOLD = 88 * Math.PI / 180;
IKSolverSystem.EULER_ORDER_NAMES = ["YXZ", "ZYX", "XZY"];

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/vmd-writer.js
var VMD_HEADER = "Vocaloid Motion Data 0002";
var HEADER_SIZE = 30;
var MODEL_NAME_SIZE = 20;
var BONE_NAME_SIZE = 15;
var MORPH_NAME_SIZE = 15;
var BONE_FRAME_SIZE = BONE_NAME_SIZE + 4 + 12 + 16 + 64;
var MORPH_FRAME_SIZE = MORPH_NAME_SIZE + 4 + 4;
var IK_NAME_SIZE = 20;
var shiftJISTable = null;
function getShiftJISTable() {
  if (shiftJISTable)
    return shiftJISTable;
  const decoder = new TextDecoder("shift-jis");
  const map = /* @__PURE__ */ new Map();
  for (let i = 0; i < 256; i++) {
    const char = decoder.decode(new Uint8Array([i]));
    if (char !== "\uFFFD")
      map.set(char, [i]);
  }
  for (let hi = 129; hi <= 252; hi++) {
    if (hi >= 160 && hi <= 223)
      continue;
    for (let lo = 64; lo <= 252; lo++) {
      if (lo === 127)
        continue;
      const char = decoder.decode(new Uint8Array([hi, lo]));
      if (char !== "\uFFFD" && !map.has(char)) {
        map.set(char, [hi, lo]);
      }
    }
  }
  shiftJISTable = map;
  return map;
}
function encodeShiftJIS(str) {
  const table = getShiftJISTable();
  const bytes = [];
  for (const char of str) {
    const b = table.get(char);
    if (b)
      bytes.push(...b);
  }
  return new Uint8Array(bytes);
}
var VMDWriter = class {
  write(clip) {
    let totalBoneFrames = 0;
    for (const frames of clip.boneTracks.values()) {
      totalBoneFrames += frames.length;
    }
    let totalMorphFrames = 0;
    for (const frames of clip.morphTracks.values()) {
      totalMorphFrames += frames.length;
    }
    const ikByFrame = /* @__PURE__ */ new Map();
    for (const [boneName, keys] of clip.ikTracks ?? []) {
      for (const key of keys) {
        const at = ikByFrame.get(key.frame);
        if (at)
          at.push({ boneName, enabled: key.enabled });
        else
          ikByFrame.set(key.frame, [{ boneName, enabled: key.enabled }]);
      }
    }
    const ikFrames = [...ikByFrame.entries()].sort((a, b) => a[0] - b[0]);
    let ikSize = 0;
    for (const [, states] of ikFrames)
      ikSize += 4 + 1 + 4 + states.length * (IK_NAME_SIZE + 1);
    const size = HEADER_SIZE + MODEL_NAME_SIZE + 4 + totalBoneFrames * BONE_FRAME_SIZE + 4 + totalMorphFrames * MORPH_FRAME_SIZE + // Camera, light and self-shadow counts, then the IK block. Written only
    // when there is IK state to carry: a plain motion stays byte-identical to
    // what this writer produced before.
    (ikFrames.length > 0 ? 4 * 4 + ikSize : 0);
    const buffer = new ArrayBuffer(size);
    const view = new DataView(buffer);
    let offset = 0;
    offset = writeFixedString(buffer, offset, VMD_HEADER, HEADER_SIZE);
    offset += MODEL_NAME_SIZE;
    view.setUint32(offset, totalBoneFrames, true);
    offset += 4;
    for (const frames of clip.boneTracks.values()) {
      for (const kf of frames) {
        offset = writeFixedShiftJIS(buffer, offset, kf.boneName, BONE_NAME_SIZE);
        view.setUint32(offset, kf.frame, true);
        offset += 4;
        view.setFloat32(offset, kf.translation.x, true);
        offset += 4;
        view.setFloat32(offset, kf.translation.y, true);
        offset += 4;
        view.setFloat32(offset, kf.translation.z, true);
        offset += 4;
        view.setFloat32(offset, kf.rotation.x, true);
        offset += 4;
        view.setFloat32(offset, kf.rotation.y, true);
        offset += 4;
        view.setFloat32(offset, kf.rotation.z, true);
        offset += 4;
        view.setFloat32(offset, kf.rotation.w, true);
        offset += 4;
        const raw = boneInterpolationToRaw(kf.interpolation);
        new Uint8Array(buffer, offset, 64).set(raw);
        offset += 64;
      }
    }
    view.setUint32(offset, totalMorphFrames, true);
    offset += 4;
    for (const frames of clip.morphTracks.values()) {
      for (const kf of frames) {
        offset = writeFixedShiftJIS(buffer, offset, kf.morphName, MORPH_NAME_SIZE);
        view.setUint32(offset, kf.frame, true);
        offset += 4;
        view.setFloat32(offset, kf.weight, true);
        offset += 4;
      }
    }
    if (ikFrames.length > 0) {
      for (let i = 0; i < 3; i++, offset += 4)
        view.setUint32(offset, 0, true);
      view.setUint32(offset, ikFrames.length, true);
      offset += 4;
      for (const [frame, states] of ikFrames) {
        view.setUint32(offset, frame, true);
        offset += 4;
        view.setUint8(offset, 1);
        offset += 1;
        view.setUint32(offset, states.length, true);
        offset += 4;
        for (const state of states) {
          offset = writeFixedShiftJIS(buffer, offset, state.boneName, IK_NAME_SIZE);
          view.setUint8(offset, state.enabled ? 1 : 0);
          offset += 1;
        }
      }
    }
    return buffer;
  }
};
function writeFixedString(buffer, offset, str, maxBytes) {
  const bytes = new Uint8Array(buffer, offset, maxBytes);
  bytes.fill(0);
  for (let i = 0; i < str.length && i < maxBytes; i++) {
    bytes[i] = str.charCodeAt(i) & 255;
  }
  return offset + maxBytes;
}
function writeFixedShiftJIS(buffer, offset, str, maxBytes) {
  const target = new Uint8Array(buffer, offset, maxBytes);
  target.fill(0);
  const encoded = encodeShiftJIS(str);
  target.set(encoded.subarray(0, maxBytes));
  return offset + maxBytes;
}
function boneInterpolationToRaw(interp) {
  const raw = new Uint8Array(64);
  raw[0] = interp.rotation[0].x;
  raw[1] = interp.rotation[1].x;
  raw[2] = interp.rotation[0].y;
  raw[3] = interp.rotation[1].y;
  raw[4] = interp.translationX[0].y;
  raw[8] = interp.translationX[1].x;
  raw[12] = interp.translationX[1].y;
  raw[16] = interp.translationY[0].x;
  raw[20] = interp.translationY[0].y;
  raw[24] = interp.translationY[1].x;
  raw[28] = interp.translationY[1].y;
  raw[32] = interp.translationZ[0].x;
  raw[36] = interp.translationZ[0].y;
  raw[40] = interp.translationZ[1].x;
  raw[44] = interp.translationZ[1].y;
  return raw;
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/model.js
var VERTEX_STRIDE = 8;
var _animSlerp = new Quat(0, 0, 0, 1);
var _animInterpT = new Vec3(0, 0, 0);
var _convOut = new Vec3(0, 0, 0);
var _convMat = new Float32Array(16);
var _blendQ = new Quat(0, 0, 0, 1);
var _blendT = new Vec3(0, 0, 0);
var _fadeEntries = [
  { name: "", time: 0, weight: 0 },
  { name: "", time: 0, weight: 0 }
];
var Model = class _Model {
  get name() {
    return this._name;
  }
  setName(value) {
    this._name = value;
  }
  // Root transform public API. Instant setters — no tween baked in; wrap in
  // your own lerp if you need smoothing. Changes are applied on the next
  // getSkinMatrices() call (once per frame during rendering).
  get position() {
    return this._position;
  }
  get rotation() {
    return this._rotation;
  }
  /** Uniform scale (default 1). Used to fit a stage.pmx to the character. */
  get scale() {
    return this._scale;
  }
  /** Whether this model renders. Hidden models skip the main, shadow, and pick passes;
   *  physics keeps running so they resume consistently. */
  get visible() {
    return this._visible;
  }
  setPosition(position) {
    this._position.set(position);
    this.rootMatrixDirty = true;
  }
  setRotation(rotation) {
    this._rotation.set(rotation);
    this.rootMatrixDirty = true;
  }
  setScale(scale) {
    this._scale = scale;
    this.rootMatrixDirty = true;
  }
  setVisible(visible) {
    this._visible = visible;
  }
  /** Called by Engine when registering the model; enables loadVmd to resolve relative paths for folder uploads. */
  setAssetContext(reader, basePath) {
    this.assetReader = reader;
    this.assetBasePath = basePath;
  }
  constructor(vertexData, indexData, textures, materials, skeleton, skinning, morphing, rigidbodies = [], joints = [], loadWarnings = []) {
    this._name = "";
    this.morphPrevMinVert = -1;
    this.morphPrevMaxVert = -1;
    this.morphPendingMinVert = -1;
    this.morphPendingMaxVert = -1;
    this.morphUploadFull = true;
    this.gpuMorphEnabled = false;
    this.morphWeightsDirty = false;
    this.textures = [];
    this.materials = [];
    this.rigidbodies = [];
    this.joints = [];
    this.loadWarnings = [];
    this.morphsDirty = false;
    this._position = Vec3.zeros();
    this._rotation = Quat.identity();
    this._scale = 1;
    this._visible = true;
    this.rootMatrixValues = new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
    this.rootMatrixDirty = false;
    this.rootIsIdentity = true;
    this.tweenTimeMs = 0;
    this.animationState = new AnimationState();
    this.boneTrackIndices = /* @__PURE__ */ new Map();
    this.morphTrackIndices = /* @__PURE__ */ new Map();
    this.lastAppliedClip = null;
    this.oneShot = null;
    this.oneShotEntries = [];
    this.clipEvents = /* @__PURE__ */ new Map();
    this.entryEventPrev = /* @__PURE__ */ new WeakMap();
    this.blendEntries = null;
    this.crossfade = null;
    this.blendBoneCursors = /* @__PURE__ */ new WeakMap();
    this.blendMorphCursors = /* @__PURE__ */ new WeakMap();
    this.blendRotAcc = null;
    this.blendTransAcc = null;
    this.blendWeightAcc = null;
    this.blendBoneGen = null;
    this.blendMorphAcc = null;
    this.blendMorphGen = null;
    this.blendGenCounter = 0;
    this.assetReader = null;
    this.assetBasePath = "";
    this.clipApplySuspended = false;
    this.boneRotationOffsets = /* @__PURE__ */ new Map();
    this.ikDisabled = /* @__PURE__ */ new Set();
    this.ikComputedSet = /* @__PURE__ */ new Set();
    this.baseVertexData = new Float32Array(vertexData);
    this.vertexData = vertexData;
    this.vertexCount = vertexData.length / VERTEX_STRIDE;
    this.indexData = indexData;
    this.textures = textures;
    this.materials = materials;
    this.skeleton = skeleton;
    this.skinning = skinning;
    this.morphing = morphing;
    this.rigidbodies = rigidbodies;
    this.joints = joints;
    this.loadWarnings = loadWarnings;
    if (this.skeleton.bones.length == 0) {
      throw new Error("Model has no bones");
    }
    this.initializeRuntimeSkeleton();
    this.initializeRuntimeMorph();
    this.initializeTweenBuffers();
    this.applyMorphs();
  }
  initializeRuntimeSkeleton() {
    const boneCount = this.skeleton.bones.length;
    const localRotations = new Array(boneCount);
    const localTranslations = new Array(boneCount);
    const worldMatrices = new Array(boneCount);
    for (let i = 0; i < boneCount; i++) {
      localRotations[i] = Quat.identity();
      localTranslations[i] = Vec3.zeros();
      worldMatrices[i] = Mat4.identity();
    }
    this.runtimeSkeleton = {
      localRotations,
      localTranslations,
      worldMatrices,
      nameIndex: this.skeleton.bones.reduce((acc, bone, index) => {
        acc[bone.name] = index;
        return acc;
      }, {})
    };
    this.initializeIKRuntime();
  }
  initializeIKRuntime() {
    const boneCount = this.skeleton.bones.length;
    const bones = this.skeleton.bones;
    const ikChainInfo = new Array(boneCount);
    for (let i = 0; i < boneCount; i++) {
      ikChainInfo[i] = {
        ikRotation: Quat.identity(),
        localRotation: Quat.identity()
      };
    }
    const ikSolvers = [];
    let solverIndex = 0;
    for (let i = 0; i < boneCount; i++) {
      const bone = bones[i];
      if (bone.ikTargetIndex !== void 0 && bone.ikLinks && bone.ikLinks.length > 0) {
        const solver = {
          index: solverIndex++,
          ikBoneIndex: i,
          targetBoneIndex: bone.ikTargetIndex,
          iterationCount: bone.ikIteration ?? 1,
          limitAngle: bone.ikLimitAngle ?? Math.PI,
          links: bone.ikLinks
        };
        ikSolvers.push(solver);
      }
    }
    this.runtimeSkeleton.ikChainInfo = ikChainInfo;
    this.runtimeSkeleton.ikSolvers = ikSolvers;
    this.buildDeformOrder();
  }
  // Precompute the bone order that computeWorldMatrices iterates every frame: every
  // bone appears after its parent. This is the exact finishing order the previous
  // recursive computeWorld() produced (walk up the not-yet-emitted ancestor chain,
  // then emit it top-down; ties broken by ascending index) — so behavior is identical,
  // minus the per-frame closure + visited-array allocation and the recursion overhead.
  buildDeformOrder() {
    const bones = this.skeleton.bones;
    const n = bones.length;
    const order = new Int32Array(n);
    const done = new Uint8Array(n);
    const stack = [];
    let k = 0;
    for (let i = 0; i < n; i++) {
      if (done[i])
        continue;
      stack.length = 0;
      let cur = i;
      while (cur >= 0 && cur < n && !done[cur]) {
        stack.push(cur);
        cur = bones[cur].parentIndex;
      }
      for (let s = stack.length - 1; s >= 0; s--) {
        const b = stack[s];
        done[b] = 1;
        order[k++] = b;
      }
    }
    this.deformOrder = order;
    const bindWorld = new Float32Array(n * 3);
    for (let idx = 0; idx < n; idx++) {
      const i = order[idx];
      const bt = bones[i].bindTranslation;
      const p = bones[i].parentIndex;
      if (p >= 0 && p < n) {
        bindWorld[i * 3 + 0] = bindWorld[p * 3 + 0] + bt[0];
        bindWorld[i * 3 + 1] = bindWorld[p * 3 + 1] + bt[1];
        bindWorld[i * 3 + 2] = bindWorld[p * 3 + 2] + bt[2];
      } else {
        bindWorld[i * 3 + 0] = bt[0];
        bindWorld[i * 3 + 1] = bt[1];
        bindWorld[i * 3 + 2] = bt[2];
      }
    }
    this.bindWorldPos = bindWorld;
  }
  initializeTweenBuffers() {
    const boneCount = this.skeleton.bones.length;
    const morphCount = this.morphing.morphs.length;
    const rotStartQuat = new Array(boneCount);
    const rotTargetQuat = new Array(boneCount);
    const transStartVec = new Array(boneCount);
    const transTargetVec = new Array(boneCount);
    for (let i = 0; i < boneCount; i++) {
      rotStartQuat[i] = Quat.identity();
      rotTargetQuat[i] = Quat.identity();
      transStartVec[i] = Vec3.zeros();
      transTargetVec[i] = Vec3.zeros();
    }
    this.tweenState = {
      // Bone rotation tweens
      rotActive: new Uint8Array(boneCount),
      rotStartQuat,
      rotTargetQuat,
      rotStartTimeMs: new Float32Array(boneCount),
      rotDurationMs: new Float32Array(boneCount),
      // Bone translation tweens
      transActive: new Uint8Array(boneCount),
      transStartVec,
      transTargetVec,
      transStartTimeMs: new Float32Array(boneCount),
      transDurationMs: new Float32Array(boneCount),
      // Morph weight tweens
      morphActive: new Uint8Array(morphCount),
      morphStartWeight: new Float32Array(morphCount),
      morphTargetWeight: new Float32Array(morphCount),
      morphStartTimeMs: new Float32Array(morphCount),
      morphDurationMs: new Float32Array(morphCount)
    };
  }
  initializeRuntimeMorph() {
    const morphCount = this.morphing.morphs.length;
    this.runtimeMorph = {
      nameIndex: this.morphing.morphs.reduce((acc, morph, index) => {
        acc[morph.name] = index;
        return acc;
      }, {}),
      weights: new Float32Array(morphCount)
    };
  }
  // Tween update - processes all tweens together with a single time reference
  // This avoids conflicts and ensures consistent timing across all tween types
  // Returns true if morph weights changed (needed for vertex buffer updates)
  updateTweens() {
    const state = this.tweenState;
    const now = this.tweenTimeMs;
    let morphChanged = false;
    const rotations = this.runtimeSkeleton.localRotations;
    const boneCount = this.skeleton.bones.length;
    for (let i = 0; i < boneCount; i++) {
      if (state.rotActive[i] !== 1)
        continue;
      const startMs = state.rotStartTimeMs[i];
      const durMs = Math.max(1, state.rotDurationMs[i]);
      const t = Math.max(0, Math.min(1, (now - startMs) / durMs));
      const e = t;
      const result = Quat.slerp(state.rotStartQuat[i], state.rotTargetQuat[i], e);
      rotations[i].set(result);
      if (t >= 1) {
        state.rotActive[i] = 0;
      }
    }
    const translations = this.runtimeSkeleton.localTranslations;
    for (let i = 0; i < boneCount; i++) {
      if (state.transActive[i] !== 1)
        continue;
      const startMs = state.transStartTimeMs[i];
      const durMs = Math.max(1, state.transDurationMs[i]);
      const t = Math.max(0, Math.min(1, (now - startMs) / durMs));
      const e = t;
      const startVec = state.transStartVec[i];
      const targetVec = state.transTargetVec[i];
      translations[i].x = startVec.x + (targetVec.x - startVec.x) * e;
      translations[i].y = startVec.y + (targetVec.y - startVec.y) * e;
      translations[i].z = startVec.z + (targetVec.z - startVec.z) * e;
      if (t >= 1) {
        state.transActive[i] = 0;
      }
    }
    const weights = this.runtimeMorph.weights;
    const morphCount = this.morphing.morphs.length;
    for (let i = 0; i < morphCount; i++) {
      if (state.morphActive[i] !== 1)
        continue;
      const startMs = state.morphStartTimeMs[i];
      const durMs = Math.max(1, state.morphDurationMs[i]);
      const t = Math.max(0, Math.min(1, (now - startMs) / durMs));
      const e = t;
      const oldWeight = weights[i];
      weights[i] = state.morphStartWeight[i] + (state.morphTargetWeight[i] - state.morphStartWeight[i]) * e;
      if (Math.abs(weights[i] - oldWeight) > 1e-6) {
        morphChanged = true;
      }
      if (t >= 1) {
        weights[i] = state.morphTargetWeight[i];
        state.morphActive[i] = 0;
        if (Math.abs(weights[i] - oldWeight) > 1e-6) {
          morphChanged = true;
        }
      }
    }
    return morphChanged;
  }
  getVertices() {
    return this.vertexData;
  }
  getTextures() {
    return this.textures;
  }
  getMaterials() {
    return this.materials;
  }
  getIndices() {
    return this.indexData;
  }
  getSkeleton() {
    return this.skeleton;
  }
  // Direct bone local-transform accessors (used by interactive gizmo drag).
  // Readers return the live runtime state — callers that want a snapshot for
  // later comparison should `.clone()` the returned Quat / copy the Vec3.
  getBoneLocalRotation(boneIndex) {
    return this.runtimeSkeleton.localRotations[boneIndex];
  }
  getBoneLocalTranslation(boneIndex) {
    return this.runtimeSkeleton.localTranslations[boneIndex];
  }
  // Raw absolute-local translation write. NOT equivalent to
  // `moveBones({ name: v }, 0)` — moveBones treats the input as VMD-relative
  // (offset from bind pose) and runs convertVMDTranslationToLocal() over it.
  // Use this when you already have the final local translation (e.g. the
  // gizmo's computed target). For rotation, just use rotateBones(..., 0).
  setBoneLocalTranslation(boneIndex, v) {
    const t = this.runtimeSkeleton.localTranslations[boneIndex];
    t.x = v.x;
    t.y = v.y;
    t.z = v.z;
    this.tweenState.transActive[boneIndex] = 0;
  }
  setClipApplySuspended(suspended) {
    this.clipApplySuspended = suspended;
  }
  isClipApplySuspended() {
    return this.clipApplySuspended;
  }
  // World bone origin (world matrix col3); unknown name → null
  getBoneWorldPosition(boneName) {
    const idx = this.runtimeSkeleton.nameIndex[boneName];
    if (idx === void 0 || idx < 0)
      return null;
    return this.runtimeSkeleton.worldMatrices[idx].getPosition();
  }
  getSkinning() {
    return this.skinning;
  }
  // True when the PMX carried a usable rigidbody section. False means the
  // model renders but has no physics — surface this in the UI instead of
  // letting it read as "physics silently broken".
  hasPhysicsData() {
    return this.rigidbodies.length > 0;
  }
  // Non-fatal PMX parse problems (truncated sections, suspicious counts…).
  getLoadWarnings() {
    return this.loadWarnings;
  }
  /** Compose a constant local rotation onto a bone AFTER every pose source (clip,
   *  blend, tween) each frame — the classic MMD "heel correction": pitch the 足首
   *  bones so a motion authored for flat shoes grounds a heeled model. Persists
   *  across play()/show(); pass null to clear. */
  setBoneRotationOffset(boneName, rotation) {
    const idx = this.runtimeSkeleton.nameIndex[boneName];
    if (idx === void 0 || idx < 0)
      return false;
    if (rotation === null)
      this.boneRotationOffsets.delete(idx);
    else
      this.boneRotationOffsets.set(idx, rotation.clone());
    return true;
  }
  getRigidbodies() {
    return this.rigidbodies;
  }
  getJoints() {
    return this.joints;
  }
  getMorphing() {
    return this.morphing;
  }
  getMorphWeights() {
    return this.runtimeMorph.weights;
  }
  // ------- Bone helpers (API) -------
  rotateBones(boneRotations, durationMs) {
    const state = this.tweenState;
    Object.values(boneRotations).forEach((q) => q.normalize());
    const now = this.tweenTimeMs;
    const dur = durationMs && durationMs > 0 ? durationMs : 0;
    for (const [name, targetQuat] of Object.entries(boneRotations)) {
      const idx = this.runtimeSkeleton.nameIndex[name] ?? -1;
      if (idx < 0 || idx >= this.skeleton.bones.length)
        continue;
      const rotations = this.runtimeSkeleton.localRotations;
      const targetNorm = targetQuat;
      if (dur === 0) {
        rotations[idx].set(targetNorm);
        state.rotActive[idx] = 0;
        continue;
      }
      const currentRot = rotations[idx];
      let sx = currentRot.x;
      let sy = currentRot.y;
      let sz = currentRot.z;
      let sw = currentRot.w;
      if (state.rotActive[idx] === 1) {
        const startMs = state.rotStartTimeMs[idx];
        const prevDur = Math.max(1, state.rotDurationMs[idx]);
        const t = Math.max(0, Math.min(1, (now - startMs) / prevDur));
        const e = t;
        const result = Quat.slerp(state.rotStartQuat[idx], state.rotTargetQuat[idx], e);
        sx = result.x;
        sy = result.y;
        sz = result.z;
        sw = result.w;
      }
      state.rotStartQuat[idx].x = sx;
      state.rotStartQuat[idx].y = sy;
      state.rotStartQuat[idx].z = sz;
      state.rotStartQuat[idx].w = sw;
      state.rotTargetQuat[idx].set(targetNorm);
      state.rotStartTimeMs[idx] = now;
      state.rotDurationMs[idx] = dur;
      state.rotActive[idx] = 1;
    }
  }
  // Move bones using VMD-style relative translations (relative to bind pose world position)
  // This is the default behavior for VMD animations
  moveBones(boneTranslations, durationMs) {
    const state = this.tweenState;
    const now = this.tweenTimeMs;
    const dur = durationMs && durationMs > 0 ? durationMs : 0;
    for (const [name, vmdRelativeTranslation] of Object.entries(boneTranslations)) {
      const idx = this.runtimeSkeleton.nameIndex[name] ?? -1;
      if (idx < 0 || idx >= this.skeleton.bones.length)
        continue;
      const translations = this.runtimeSkeleton.localTranslations;
      const localTranslation = this.convertVMDTranslationToLocal(idx, vmdRelativeTranslation);
      const [tx, ty, tz] = [localTranslation.x, localTranslation.y, localTranslation.z];
      if (dur === 0) {
        translations[idx].x = tx;
        translations[idx].y = ty;
        translations[idx].z = tz;
        state.transActive[idx] = 0;
        continue;
      }
      const currentTrans = translations[idx];
      let sx = currentTrans.x;
      let sy = currentTrans.y;
      let sz = currentTrans.z;
      if (state.transActive[idx] === 1) {
        const startMs = state.transStartTimeMs[idx];
        const prevDur = Math.max(1, state.transDurationMs[idx]);
        const t = Math.max(0, Math.min(1, (now - startMs) / prevDur));
        const e = t;
        const startVec = state.transStartVec[idx];
        const targetVec = state.transTargetVec[idx];
        sx = startVec.x + (targetVec.x - startVec.x) * e;
        sy = startVec.y + (targetVec.y - startVec.y) * e;
        sz = startVec.z + (targetVec.z - startVec.z) * e;
      }
      state.transStartVec[idx].x = sx;
      state.transStartVec[idx].y = sy;
      state.transStartVec[idx].z = sz;
      state.transTargetVec[idx].x = tx;
      state.transTargetVec[idx].y = ty;
      state.transTargetVec[idx].z = tz;
      state.transStartTimeMs[idx] = now;
      state.transDurationMs[idx] = dur;
      state.transActive[idx] = 1;
    }
  }
  // VMD translation (world delta from bind pose) → bone local space; optional rotation for animation vs IK
  // Returns a REUSED scratch Vec3 (_convOut) — callers must copy immediately (they do:
  // .set() / destructure). Zero allocation; result is bit-identical to the previous
  // recursive implementation (verified numerically).
  convertVMDTranslationToLocal(boneIdx, vmdRelativeTranslation, rotation) {
    const bone = this.skeleton.bones[boneIdx];
    const bindWorld = this.bindWorldPos;
    const bt = bone.bindTranslation;
    const p = bone.parentIndex;
    const bi3 = boneIdx * 3;
    const targetX = bindWorld[bi3 + 0] + vmdRelativeTranslation.x;
    const targetY = bindWorld[bi3 + 1] + vmdRelativeTranslation.y;
    const targetZ = bindWorld[bi3 + 2] + vmdRelativeTranslation.z;
    const px = p >= 0 ? bindWorld[p * 3 + 0] : 0;
    const py = p >= 0 ? bindWorld[p * 3 + 1] : 0;
    const pz = p >= 0 ? bindWorld[p * 3 + 2] : 0;
    const abx = targetX - px - bt[0];
    const aby = targetY - py - bt[1];
    const abz = targetZ - pz - bt[2];
    const q = rotation ?? this.runtimeSkeleton.localRotations[boneIdx];
    const qlen = Math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    let ix, iy, iz, iw;
    if (qlen === 0) {
      ix = 0;
      iy = 0;
      iz = 0;
      iw = 1;
    } else {
      const inv = 1 / qlen;
      ix = -q.x * inv;
      iy = -q.y * inv;
      iz = -q.z * inv;
      iw = q.w * inv;
    }
    Mat4.fromQuatInto(ix, iy, iz, iw, _convMat, 0);
    const rm = _convMat;
    _convOut.setXYZ(rm[0] * abx + rm[4] * aby + rm[8] * abz, rm[1] * abx + rm[5] * aby + rm[9] * abz, rm[2] * abx + rm[6] * aby + rm[10] * abz);
    return _convOut;
  }
  getWorldMatrices() {
    return this.runtimeSkeleton.worldMatrices;
  }
  getBoneWorldMatrices() {
    const boneCount = this.skeleton.bones.length;
    const worldMats = this.runtimeSkeleton.worldMatrices;
    const result = new Float32Array(boneCount * 16);
    for (let i = 0; i < boneCount; i++) {
      result.set(worldMats[i].values, i * 16);
    }
    return result;
  }
  getBoneInverseBindMatrices() {
    return this.skeleton.inverseBindMatrices;
  }
  getSkinMatrices() {
    const boneCount = this.skeleton.bones.length;
    const worldMats = this.runtimeSkeleton.worldMatrices;
    const invBindMats = this.skeleton.inverseBindMatrices;
    if (!this.skinMatricesArray || this.skinMatricesArray.length !== boneCount * 16) {
      this.skinMatricesArray = new Float32Array(boneCount * 16);
    }
    const skinMatrices = this.skinMatricesArray;
    if (this.rootMatrixDirty) {
      const p = this._position, r = this._rotation, s = this._scale;
      Mat4.fromPositionRotationScaleInto(p.x, p.y, p.z, r.x, r.y, r.z, r.w, s, this.rootMatrixValues);
      this.rootIsIdentity = p.x === 0 && p.y === 0 && p.z === 0 && r.x === 0 && r.y === 0 && r.z === 0 && r.w === 1 && s === 1;
      this.rootMatrixDirty = false;
    }
    if (this.rootIsIdentity) {
      for (let i = 0; i < boneCount; i++) {
        const off = i * 16;
        Mat4.multiplyArrays(worldMats[i].values, 0, invBindMats, off, skinMatrices, off);
      }
    } else {
      const rootVals = this.rootMatrixValues;
      const tmp = scratchMat4Values[1];
      for (let i = 0; i < boneCount; i++) {
        const off = i * 16;
        Mat4.multiplyArrays(rootVals, 0, worldMats[i].values, 0, tmp, 0);
        Mat4.multiplyArrays(tmp, 0, invBindMats, off, skinMatrices, off);
      }
    }
    return skinMatrices;
  }
  setMorphWeight(name, weight, durationMs) {
    const idx = this.runtimeMorph.nameIndex[name] ?? -1;
    if (idx < 0 || idx >= this.runtimeMorph.weights.length)
      return;
    const clampedWeight = Math.max(0, Math.min(1, weight));
    const dur = durationMs && durationMs > 0 ? durationMs : 0;
    if (dur === 0) {
      this.runtimeMorph.weights[idx] = clampedWeight;
      this.tweenState.morphActive[idx] = 0;
      this.applyMorphs();
      try {
        Engine.getInstance().markVertexBufferDirty(this);
      } catch {
      }
      return;
    }
    const state = this.tweenState;
    const now = this.tweenTimeMs;
    let startWeight = this.runtimeMorph.weights[idx];
    if (state.morphActive[idx] === 1) {
      const startMs = state.morphStartTimeMs[idx];
      const prevDur = Math.max(1, state.morphDurationMs[idx]);
      const t = Math.max(0, Math.min(1, (now - startMs) / prevDur));
      const e = t;
      startWeight = state.morphStartWeight[idx] + (state.morphTargetWeight[idx] - state.morphStartWeight[idx]) * e;
    }
    state.morphStartWeight[idx] = startWeight;
    state.morphTargetWeight[idx] = clampedWeight;
    state.morphStartTimeMs[idx] = now;
    state.morphDurationMs[idx] = dur;
    state.morphActive[idx] = 1;
    this.runtimeMorph.weights[idx] = startWeight;
    this.applyMorphs();
  }
  applyMorphs() {
    const vertexCount = this.vertexCount;
    const morphCount = this.morphing.morphs.length;
    const weights = this.runtimeMorph.weights;
    if (!this.morphEffectiveWeights || this.morphEffectiveWeights.length !== morphCount) {
      this.morphEffectiveWeights = new Float32Array(morphCount);
    }
    const effectiveWeights = this.morphEffectiveWeights;
    effectiveWeights.set(weights);
    for (let morphIdx = 0; morphIdx < morphCount; morphIdx++) {
      const morph = this.morphing.morphs[morphIdx];
      if (morph.type === 0 && morph.groupReferences) {
        const groupWeight = weights[morphIdx];
        if (groupWeight > 1e-4) {
          for (const ref of morph.groupReferences) {
            if (ref.morphIndex >= 0 && ref.morphIndex < morphCount) {
              effectiveWeights[ref.morphIndex] += groupWeight * ref.ratio;
            }
          }
        }
      }
    }
    for (let i = 0; i < morphCount; i++) {
      effectiveWeights[i] = Math.max(0, Math.min(1, effectiveWeights[i]));
    }
    if (this.gpuMorphEnabled) {
      this.morphWeightsDirty = true;
      return;
    }
    if (this.morphPrevMaxVert >= 0) {
      const s = this.morphPrevMinVert * VERTEX_STRIDE;
      const e = (this.morphPrevMaxVert + 1) * VERTEX_STRIDE;
      this.vertexData.set(this.baseVertexData.subarray(s, e), s);
    }
    let curMinVert = -1;
    let curMaxVert = -1;
    for (let morphIdx = 0; morphIdx < morphCount; morphIdx++) {
      const effectiveWeight = effectiveWeights[morphIdx];
      if (effectiveWeight === 0 || effectiveWeight < 1e-4)
        continue;
      const morph = this.morphing.morphs[morphIdx];
      if (morph.type !== 1)
        continue;
      for (const vertexOffset of morph.vertexOffsets) {
        const vIdx = vertexOffset.vertexIndex;
        if (vIdx < 0 || vIdx >= vertexCount)
          continue;
        const offsetX = vertexOffset.positionOffset[0];
        const offsetY = vertexOffset.positionOffset[1];
        const offsetZ = vertexOffset.positionOffset[2];
        if (Math.abs(offsetX) < 1e-4 && Math.abs(offsetY) < 1e-4 && Math.abs(offsetZ) < 1e-4) {
          continue;
        }
        const vertexIdx = vIdx * VERTEX_STRIDE;
        this.vertexData[vertexIdx] += offsetX * effectiveWeight;
        this.vertexData[vertexIdx + 1] += offsetY * effectiveWeight;
        this.vertexData[vertexIdx + 2] += offsetZ * effectiveWeight;
        if (curMinVert < 0 || vIdx < curMinVert)
          curMinVert = vIdx;
        if (vIdx > curMaxVert)
          curMaxVert = vIdx;
      }
    }
    let dirtyMin = curMinVert;
    let dirtyMax = curMaxVert;
    if (this.morphPrevMaxVert >= 0) {
      if (dirtyMin < 0 || this.morphPrevMinVert < dirtyMin)
        dirtyMin = this.morphPrevMinVert;
      if (this.morphPrevMaxVert > dirtyMax)
        dirtyMax = this.morphPrevMaxVert;
    }
    if (dirtyMin >= 0 && dirtyMax >= 0) {
      this.morphPendingMinVert = this.morphPendingMinVert < 0 ? dirtyMin : Math.min(this.morphPendingMinVert, dirtyMin);
      this.morphPendingMaxVert = this.morphPendingMaxVert < 0 ? dirtyMax : Math.max(this.morphPendingMaxVert, dirtyMax);
    }
    this.morphPrevMinVert = curMinVert;
    this.morphPrevMaxVert = curMaxVert;
  }
  // ── GPU morph path support ──
  // Called by the engine once it has created the compute buffers for this model; switches
  // applyMorphs to the weights-only branch.
  enableGpuMorphs() {
    this.gpuMorphEnabled = true;
  }
  // True (once) when morph weights changed since the last check — the engine then uploads
  // getEffectiveMorphWeights() and dispatches the compute pass.
  consumeMorphWeightsDirty() {
    const d = this.morphWeightsDirty;
    this.morphWeightsDirty = false;
    return d;
  }
  // Effective (group-resolved, clamped) morph weights for GPU upload. Ensures they're
  // computed at least once even before the first weight change.
  getEffectiveMorphWeights() {
    if (!this.morphEffectiveWeights)
      this.applyMorphs();
    return this.morphEffectiveWeights ?? new Float32Array(0);
  }
  // Build the CSR inversion of vertex-morph offsets for the GPU compute pass. Returns null
  // when the model has no vertex-morph offsets (no GPU path needed). Entries for each vertex
  // are emitted in ascending morph-index order, matching the CPU accumulation order.
  buildMorphComputeData() {
    const V2 = this.vertexCount;
    const M = this.morphing.morphs.length;
    const morphs = this.morphing.morphs;
    const EPS = 1e-4;
    const isLive = (o) => o.vertexIndex >= 0 && o.vertexIndex < V2 && (Math.abs(o.positionOffset[0]) >= EPS || Math.abs(o.positionOffset[1]) >= EPS || Math.abs(o.positionOffset[2]) >= EPS);
    const counts = new Uint32Array(V2);
    for (let m = 0; m < M; m++) {
      const morph = morphs[m];
      if (morph.type !== 1)
        continue;
      for (const o of morph.vertexOffsets)
        if (isLive(o))
          counts[o.vertexIndex]++;
    }
    const rowStart = new Uint32Array(V2 + 1);
    let acc = 0;
    for (let v = 0; v < V2; v++) {
      rowStart[v] = acc;
      acc += counts[v];
    }
    rowStart[V2] = acc;
    const E = acc;
    if (E === 0)
      return null;
    const colMorph = new Uint32Array(E);
    const colOffset = new Float32Array(E * 3);
    const fill = new Uint32Array(V2);
    for (let m = 0; m < M; m++) {
      const morph = morphs[m];
      if (morph.type !== 1)
        continue;
      for (const o of morph.vertexOffsets) {
        if (!isLive(o))
          continue;
        const v = o.vertexIndex;
        const p = rowStart[v] + fill[v]++;
        colMorph[p] = m;
        colOffset[p * 3] = o.positionOffset[0];
        colOffset[p * 3 + 1] = o.positionOffset[1];
        colOffset[p * 3 + 2] = o.positionOffset[2];
      }
    }
    const basePositions = new Float32Array(V2 * 3);
    for (let v = 0; v < V2; v++) {
      const vi = v * VERTEX_STRIDE;
      basePositions[v * 3] = this.baseVertexData[vi];
      basePositions[v * 3 + 1] = this.baseVertexData[vi + 1];
      basePositions[v * 3 + 2] = this.baseVertexData[vi + 2];
    }
    return { basePositions, rowStart, colMorph, colOffset, morphCount: M, vertexCount: V2, entryCount: E };
  }
  // Consume the pending morph vertex-upload range for the engine. Returns null when a
  // full upload is needed (first time after load, or nothing tracked), else the inclusive
  // [minVert, maxVert] slice that changed. Resets pending state.
  consumeVertexUploadRange() {
    if (this.morphUploadFull || this.morphPendingMaxVert < 0) {
      this.morphUploadFull = false;
      this.morphPendingMinVert = -1;
      this.morphPendingMaxVert = -1;
      return null;
    }
    const range = { minVert: this.morphPendingMinVert, maxVert: this.morphPendingMaxVert };
    this.morphPendingMinVert = -1;
    this.morphPendingMaxVert = -1;
    return range;
  }
  buildClipFromVmdKeyFrames(vmdKeyFrames) {
    const boneTracksByBone = {};
    for (const keyFrame of vmdKeyFrames) {
      for (const bf of keyFrame.boneFrames) {
        if (!boneTracksByBone[bf.boneName])
          boneTracksByBone[bf.boneName] = [];
        boneTracksByBone[bf.boneName].push({
          frame: bf.frame,
          rotation: bf.rotation,
          translation: bf.translation,
          interpolation: rawInterpolationToBoneInterpolation(bf.interpolation)
        });
      }
    }
    const boneTracks = /* @__PURE__ */ new Map();
    for (const name in boneTracksByBone) {
      const keyframes = boneTracksByBone[name];
      const sorted = [...keyframes].sort((a, b) => a.frame - b.frame);
      boneTracks.set(name, sorted.map((kf) => ({
        boneName: name,
        frame: kf.frame,
        rotation: kf.rotation,
        translation: kf.translation,
        interpolation: kf.interpolation
      })));
    }
    const morphTracksByMorph = {};
    for (const keyFrame of vmdKeyFrames) {
      for (const mf of keyFrame.morphFrames) {
        if (!morphTracksByMorph[mf.morphName])
          morphTracksByMorph[mf.morphName] = [];
        morphTracksByMorph[mf.morphName].push({ frame: mf.frame, weight: mf.weight });
      }
    }
    const morphTracks = /* @__PURE__ */ new Map();
    for (const name in morphTracksByMorph) {
      const keyframes = morphTracksByMorph[name];
      const sorted = [...keyframes].sort((a, b) => a.frame - b.frame);
      morphTracks.set(name, sorted.map((kf) => ({
        morphName: name,
        frame: kf.frame,
        weight: kf.weight
      })));
    }
    let maxFrame = 0;
    for (const frames of boneTracks.values()) {
      if (frames.length > 0)
        maxFrame = Math.max(maxFrame, frames[frames.length - 1].frame);
    }
    for (const frames of morphTracks.values()) {
      if (frames.length > 0)
        maxFrame = Math.max(maxFrame, frames[frames.length - 1].frame);
    }
    return { boneTracks, morphTracks, frameCount: maxFrame };
  }
  loadVmd(name, urlOrRelative) {
    const loadBuffer = () => {
      const u = urlOrRelative.trim();
      const useSiteFetch = u.startsWith("http://") || u.startsWith("https://") || u.startsWith("/") || u.startsWith("blob:") || u.startsWith("data:");
      if (useSiteFetch) {
        return fetch(u).then((r) => {
          if (!r.ok)
            throw new Error(`Failed to fetch VMD ${u}: ${r.status}`);
          return r.arrayBuffer();
        });
      }
      if (this.assetReader) {
        return this.assetReader.readBinary(joinAssetPath(this.assetBasePath, u));
      }
      return fetch(u).then((r) => {
        if (!r.ok)
          throw new Error(`Failed to fetch VMD ${u}: ${r.status}`);
        return r.arrayBuffer();
      });
    };
    return loadBuffer().then((buf) => {
      const vmdKeyFrames = VMDLoader.loadFromBuffer(buf);
      const clip = this.buildClipFromVmdKeyFrames(vmdKeyFrames);
      const ikFrames = VMDLoader.loadIkFromBuffer(buf);
      if (ikFrames.length > 0) {
        const ikTracks = /* @__PURE__ */ new Map();
        for (const record of ikFrames) {
          for (const state of record.states) {
            const track = ikTracks.get(state.boneName);
            if (track)
              track.push({ frame: record.frame, enabled: state.enabled });
            else
              ikTracks.set(state.boneName, [{ frame: record.frame, enabled: state.enabled }]);
          }
        }
        for (const track of ikTracks.values())
          track.sort((a, b) => a.frame - b.frame);
        clip.ikTracks = ikTracks;
      }
      this.animationState.loadAnimation(name, clip);
    });
  }
  loadClip(name, clip) {
    this.animationState.loadAnimation(name, clip);
  }
  resetAllBones() {
    for (let boneIdx = 0; boneIdx < this.skeleton.bones.length; boneIdx++) {
      const localRot = this.runtimeSkeleton.localRotations[boneIdx];
      const localTrans = this.runtimeSkeleton.localTranslations[boneIdx];
      localRot.set(Quat.identity());
      localTrans.set(Vec3.zeros());
    }
    this.computeWorldMatrices();
  }
  resetAllMorphs() {
    for (let morphIdx = 0; morphIdx < this.morphing.morphs.length; morphIdx++) {
      const morphName = this.morphing.morphs[morphIdx].name;
      this.setMorphWeight(morphName, 0);
    }
    this.morphsDirty = true;
    this.applyMorphs();
  }
  getClip(name) {
    return this.animationState.getAnimationClip(name);
  }
  exportVmd(name) {
    const clip = this.animationState.getAnimationClip(name);
    if (!clip)
      throw new Error(`Animation clip "${name}" not found`);
    return new VMDWriter().write(clip);
  }
  play(name, options) {
    this.clipApplySuspended = false;
    if (name === void 0) {
      this.animationState.play();
      return;
    }
    this.blendEntries = null;
    this.crossfade = null;
    this.oneShot = null;
    this.resetAllBones();
    this.resetAllMorphs();
    return this.animationState.play(name, options);
  }
  show(name) {
    this.blendEntries = null;
    this.crossfade = null;
    this.oneShot = null;
    this.resetAllBones();
    this.resetAllMorphs();
    this.animationState.show(name);
  }
  /** Drive the pose from N weighted clips; the caller owns every clock (see BlendEntry).
   *  The entries array is held by reference and read each update, so a per-frame driver
   *  can mutate it in place without re-calling. Cleared by play(name)/show()/stop()/
   *  clearAnimation()/crossfadeTo(). The single-clip player keeps ticking underneath
   *  but stops writing the pose while a blend is set. */
  setBlendPose(entries) {
    this.blendEntries = entries;
    this.crossfade = null;
    this.clipApplySuspended = false;
  }
  clearBlendPose() {
    this.blendEntries = null;
  }
  /** Play a clip ONCE over whatever currently drives the pose — the locomotion blend,
   *  a playing clip, a crossfade, or rest. The background keeps advancing underneath;
   *  fade-in ramps the one-shot over it and fade-out returns to whatever the
   *  background is doing by then. Replaces any active one-shot immediately. */
  playOneShot(name, options) {
    const clip = this.animationState.getAnimationClip(name);
    if (!clip || clip.frameCount <= 0 || !Number.isFinite(clip.frameCount))
      return false;
    const duration = clip.frameCount / FPS;
    const fadeIn = Math.max(0, options?.fadeIn ?? 0.15);
    const fadeOut = Math.max(0, Math.min(options?.fadeOut ?? 0.25, duration));
    this.oneShot = { name, time: 0, duration, fadeIn, fadeOut, cancelW: 1, cancelling: false, onEnd: options?.onEnd ?? null };
    this.clipApplySuspended = false;
    return true;
  }
  /** Fade the active one-shot out early over `fadeOut` seconds (default 0.2). */
  cancelOneShot(fadeOut = 0.2) {
    if (!this.oneShot)
      return;
    if (fadeOut <= 0) {
      this.oneShot = null;
      return;
    }
    this.oneShot.cancelling = true;
    this.oneShot.fadeOut = fadeOut;
  }
  /** Name of the active one-shot, or null. */
  getOneShot() {
    return this.oneShot?.name ?? null;
  }
  /** Fire `callback` whenever `clip`'s playback crosses `time` (seconds) with at
   *  least `minWeight` influence (default 0.1) — on any path: blend entries,
   *  one-shots, crossfades, or plain play. Loop wraps fire correctly; hard cursor
   *  jumps may occasionally fire or skip (events are for sfx-grade timing, not
   *  logic). Returns an unsubscribe function. */
  addClipEvent(clip, time, callback, options) {
    let list = this.clipEvents.get(clip);
    if (!list) {
      list = [];
      this.clipEvents.set(clip, list);
    }
    const def = { time, minWeight: options?.minWeight ?? 0.1, callback };
    list.push(def);
    return () => {
      const i = list.indexOf(def);
      if (i >= 0)
        list.splice(i, 1);
    };
  }
  fireClipEvents(name, prev, now, weight) {
    const evs = this.clipEvents.get(name);
    if (!evs || evs.length === 0)
      return;
    const wrapped = now < prev;
    for (let i = 0; i < evs.length; i++) {
      const ev = evs[i];
      if (weight < ev.minWeight)
        continue;
      const hit = wrapped ? ev.time > prev || ev.time <= now : ev.time > prev && ev.time <= now;
      if (hit)
        ev.callback({ clip: name, time: ev.time, weight });
    }
  }
  /** Per-entry cursor memory for event crossing detection; keyed on entry object
   *  identity (controllers reuse their arrays, so this stays warm). */
  trackEntryEvents(e) {
    const prev = this.entryEventPrev.get(e);
    if (prev === void 0) {
      this.entryEventPrev.set(e, { name: e.name, time: e.time });
      return;
    }
    if (prev.name === e.name && prev.time !== e.time)
      this.fireClipEvents(e.name, prev.time, e.time, e.weight);
    prev.name = e.name;
    prev.time = e.time;
  }
  /** Fade from the currently playing clip (or from the rest pose when nothing plays)
   *  into `name` over `seconds`. The target starts at frame 0 and becomes the current
   *  clip immediately — progress, looping and the camera clock report the target for
   *  the whole fade. Bones only the outgoing clip animates ease back to rest. */
  crossfadeTo(name, seconds, options) {
    if (!this.animationState.hasAnimation(name))
      return false;
    this.blendEntries = null;
    this.oneShot = null;
    this.clipApplySuspended = false;
    const fromName = this.animationState.getCurrentAnimation();
    const fromFrame = this.animationState.getCurrentFrame();
    const fromLoop = this.animationState.getProgress().looping;
    this.animationState.forcePlay(name, options?.loop ?? false);
    if (seconds <= 0 || fromName === name) {
      this.crossfade = null;
      return true;
    }
    this.crossfade = { fromName, fromFrame, fromLoop, elapsed: 0, duration: seconds };
    return true;
  }
  pause() {
    this.animationState.pause();
  }
  stop() {
    this.blendEntries = null;
    this.crossfade = null;
    this.oneShot = null;
    this.animationState.stop();
  }
  /** Deactivate the current clip entirely (stop + forget). Unlike stop(), the
   *  pose is no longer re-applied each frame afterwards — follow with
   *  resetAllBones()/resetAllMorphs() to return to the bind pose. */
  clearAnimation() {
    this.blendEntries = null;
    this.crossfade = null;
    this.oneShot = null;
    this.animationState.clear();
  }
  // Seek by absolute timeline seconds, not frame index.
  seek(seconds) {
    this.clipApplySuspended = false;
    this.crossfade = null;
    this.animationState.seek(seconds);
  }
  getAnimationProgress() {
    const p = this.animationState.getProgress();
    return {
      current: p.current,
      duration: p.duration,
      percentage: p.percentage,
      animationName: p.animationName,
      looping: p.looping,
      playing: p.playing,
      paused: p.paused
    };
  }
  static upperBound(frame, keyFrames, startIdx = 0) {
    let left = startIdx, right = keyFrames.length;
    while (left < right) {
      const mid = Math.floor((left + right) / 2);
      if (keyFrames[mid].frame <= frame)
        left = mid + 1;
      else
        right = mid;
    }
    return left;
  }
  findKeyframeIndex(frame, keyFrames, cachedIdx) {
    if (keyFrames.length === 0)
      return -1;
    if (cachedIdx >= 0 && cachedIdx < keyFrames.length) {
      const currentFrame = keyFrames[cachedIdx].frame;
      const nextFrame = cachedIdx + 1 < keyFrames.length ? keyFrames[cachedIdx + 1].frame : Infinity;
      if (frame >= currentFrame && frame < nextFrame) {
        return cachedIdx;
      }
    }
    const idx = _Model.upperBound(frame, keyFrames, 0) - 1;
    return idx;
  }
  /** Step the IK state to `frame`. VMD IK keys are steps: a state holds until
   *  the next one changes it, so this is a lookup, not an interpolation. */
  applyIkFromClip(clip, frame) {
    if (!clip.ikTracks || clip.ikTracks.size === 0) {
      if (this.ikDisabled.size > 0)
        this.ikDisabled.clear();
      return;
    }
    this.ikDisabled.clear();
    for (const [boneName, keys] of clip.ikTracks) {
      const index = this.runtimeSkeleton.nameIndex[boneName];
      if (index === void 0 || index < 0 || keys.length === 0)
        continue;
      let state = keys[0].frame <= frame ? keys[0].enabled : true;
      for (let i = 1; i < keys.length && keys[i].frame <= frame; i++)
        state = keys[i].enabled;
      if (!state)
        this.ikDisabled.add(index);
    }
  }
  /** Sample one bone track at `frame` into outRot + outVmdTrans. The translation is
   *  VMD-space (bind-relative), NOT yet converted to bone-local — callers convert with
   *  convertVMDTranslationToLocal once they know the final rotation. The cursor cache
   *  belongs to the caller (single-clip path vs per-clip blend caches). Returns false
   *  for an empty track. */
  sampleBoneTrackInto(boneName, keyFrames, frame, cursors, outRot, outVmdTrans) {
    if (keyFrames.length === 0)
      return false;
    const cachedIdx = cursors.get(boneName) ?? -1;
    const clampedFrame = Math.max(keyFrames[0].frame, Math.min(keyFrames[keyFrames.length - 1].frame, frame));
    const idx = this.findKeyframeIndex(clampedFrame, keyFrames, cachedIdx);
    if (idx < 0)
      return false;
    cursors.set(boneName, idx);
    const frameA = keyFrames[idx];
    const frameB = keyFrames[idx + 1];
    if (!frameB) {
      outRot.set(frameA.rotation);
      outVmdTrans.set(frameA.translation);
    } else {
      const frameDelta = frameB.frame - frameA.frame;
      const gradient = frameDelta > 0 ? (clampedFrame - frameA.frame) / frameDelta : 0;
      const interp = frameB.interpolation;
      const rotT = interpolateControlPoints(interp.rotation, gradient);
      Quat.slerpInto(frameA.rotation, frameB.rotation, rotT, outRot);
      const txWeight = interpolateControlPoints(interp.translationX, gradient);
      const tyWeight = interpolateControlPoints(interp.translationY, gradient);
      const tzWeight = interpolateControlPoints(interp.translationZ, gradient);
      outVmdTrans.setXYZ(frameA.translation.x + (frameB.translation.x - frameA.translation.x) * txWeight, frameA.translation.y + (frameB.translation.y - frameA.translation.y) * tyWeight, frameA.translation.z + (frameB.translation.z - frameA.translation.z) * tzWeight);
    }
    return true;
  }
  /** Sample one morph track at `frame` (linear weight lerp). Returns NaN for an empty track. */
  sampleMorphTrack(morphName, keyFrames, frame, cursors) {
    if (keyFrames.length === 0)
      return NaN;
    const cachedIdx = cursors.get(morphName) ?? -1;
    const clampedFrame = Math.max(keyFrames[0].frame, Math.min(keyFrames[keyFrames.length - 1].frame, frame));
    const idx = this.findKeyframeIndex(clampedFrame, keyFrames, cachedIdx);
    if (idx < 0)
      return NaN;
    cursors.set(morphName, idx);
    const frameA = keyFrames[idx];
    const frameB = keyFrames[idx + 1];
    return frameB ? frameA.weight + (frameB.weight - frameA.weight) * (frameB.frame > frameA.frame ? (clampedFrame - frameA.frame) / (frameB.frame - frameA.frame) : 0) : frameA.weight;
  }
  applyPoseFromClip(clip, frame) {
    if (!clip)
      return;
    this.applyIkFromClip(clip, frame);
    if (clip !== this.lastAppliedClip) {
      this.boneTrackIndices.clear();
      this.morphTrackIndices.clear();
      this.lastAppliedClip = clip;
    }
    for (const [boneName, keyFrames] of clip.boneTracks.entries()) {
      if (!this.sampleBoneTrackInto(boneName, keyFrames, frame, this.boneTrackIndices, _animSlerp, _animInterpT))
        continue;
      const boneIdx = this.runtimeSkeleton.nameIndex[boneName];
      if (boneIdx === void 0)
        continue;
      const localTranslation = this.convertVMDTranslationToLocal(boneIdx, _animInterpT, _animSlerp);
      this.runtimeSkeleton.localRotations[boneIdx].set(_animSlerp);
      this.runtimeSkeleton.localTranslations[boneIdx].set(localTranslation);
    }
    for (const [morphName, keyFrames] of clip.morphTracks.entries()) {
      const weight = this.sampleMorphTrack(morphName, keyFrames, frame, this.morphTrackIndices);
      if (Number.isNaN(weight))
        continue;
      const morphIdx = this.runtimeMorph.nameIndex[morphName];
      if (morphIdx === void 0)
        continue;
      this.runtimeMorph.weights[morphIdx] = weight;
      this.morphsDirty = true;
    }
  }
  /** Weighted N-clip pose blend. Rotations accumulate by hemisphere-aligned weighted
   *  sum then normalize (nlerp generalized to N inputs); VMD-space translations lerp.
   *  A bone missing from a clip contributes that clip's share of the REST pose, so a
   *  weight sum below 1 fades toward rest — that is also how crossfading from "no
   *  clip" works. IK on/off state follows the highest-weight entry. */
  applyBlendedPose(entries) {
    let total = 0;
    let live = 0;
    let domClip = null;
    let domFrame = 0;
    let domWeight = 0;
    for (let i = 0; i < entries.length; i++) {
      const e = entries[i];
      if (!(e.weight > 1e-6))
        continue;
      const clip = this.animationState.getAnimationClip(e.name);
      if (!clip)
        continue;
      total += e.weight;
      live++;
      if (e.weight > domWeight) {
        domWeight = e.weight;
        domClip = clip;
        domFrame = e.time * FPS;
      }
    }
    if (live === 0 || domClip === null)
      return;
    const norm = total > 1 ? 1 / total : 1;
    this.applyIkFromClip(domClip, domFrame);
    if (this.blendRotAcc === null) {
      const boneCount2 = this.runtimeSkeleton.localRotations.length;
      this.blendRotAcc = Array.from({ length: boneCount2 }, () => new Quat(0, 0, 0, 0));
      this.blendTransAcc = Array.from({ length: boneCount2 }, () => new Vec3(0, 0, 0));
      this.blendWeightAcc = new Float32Array(boneCount2);
      this.blendBoneGen = new Int32Array(boneCount2).fill(-1);
      this.blendMorphAcc = new Float32Array(this.runtimeMorph.weights.length);
      this.blendMorphGen = new Int32Array(this.runtimeMorph.weights.length).fill(-1);
    }
    const rotAcc = this.blendRotAcc;
    const transAcc = this.blendTransAcc;
    const weightAcc = this.blendWeightAcc;
    const boneGen = this.blendBoneGen;
    const morphAcc = this.blendMorphAcc;
    const morphGen = this.blendMorphGen;
    const gen = ++this.blendGenCounter;
    for (let i = 0; i < entries.length; i++) {
      const e = entries[i];
      if (!(e.weight > 1e-6))
        continue;
      const clip = this.animationState.getAnimationClip(e.name);
      if (!clip)
        continue;
      const w = e.weight * norm;
      const frame = e.time * FPS;
      if (this.clipEvents.size > 0)
        this.trackEntryEvents(e);
      let cursors = this.blendBoneCursors.get(clip);
      if (!cursors) {
        cursors = /* @__PURE__ */ new Map();
        this.blendBoneCursors.set(clip, cursors);
      }
      for (const [boneName, keyFrames] of clip.boneTracks.entries()) {
        if (!this.sampleBoneTrackInto(boneName, keyFrames, frame, cursors, _blendQ, _blendT))
          continue;
        const boneIdx = this.runtimeSkeleton.nameIndex[boneName];
        if (boneIdx === void 0)
          continue;
        const r = rotAcc[boneIdx];
        const t = transAcc[boneIdx];
        if (boneGen[boneIdx] !== gen) {
          boneGen[boneIdx] = gen;
          r.setXYZW(_blendQ.x * w, _blendQ.y * w, _blendQ.z * w, _blendQ.w * w);
          t.setXYZ(_blendT.x * w, _blendT.y * w, _blendT.z * w);
          weightAcc[boneIdx] = w;
        } else {
          const d = r.x * _blendQ.x + r.y * _blendQ.y + r.z * _blendQ.z + r.w * _blendQ.w;
          const s = d < 0 ? -w : w;
          r.x += _blendQ.x * s;
          r.y += _blendQ.y * s;
          r.z += _blendQ.z * s;
          r.w += _blendQ.w * s;
          t.x += _blendT.x * w;
          t.y += _blendT.y * w;
          t.z += _blendT.z * w;
          weightAcc[boneIdx] += w;
        }
      }
      let morphCursors = this.blendMorphCursors.get(clip);
      if (!morphCursors) {
        morphCursors = /* @__PURE__ */ new Map();
        this.blendMorphCursors.set(clip, morphCursors);
      }
      for (const [morphName, keyFrames] of clip.morphTracks.entries()) {
        const weight = this.sampleMorphTrack(morphName, keyFrames, frame, morphCursors);
        if (Number.isNaN(weight))
          continue;
        const morphIdx = this.runtimeMorph.nameIndex[morphName];
        if (morphIdx === void 0)
          continue;
        if (morphGen[morphIdx] !== gen) {
          morphGen[morphIdx] = gen;
          morphAcc[morphIdx] = weight * w;
        } else {
          morphAcc[morphIdx] += weight * w;
        }
      }
    }
    const boneCount = rotAcc.length;
    for (let i = 0; i < boneCount; i++) {
      if (boneGen[i] !== gen)
        continue;
      const r = rotAcc[i];
      const wSum = weightAcc[i];
      if (wSum < 1) {
        const rest = 1 - wSum;
        r.w += r.w < 0 ? -rest : rest;
      }
      const len = Math.sqrt(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w);
      if (len > 1e-8) {
        const inv = 1 / len;
        _blendQ.setXYZW(r.x * inv, r.y * inv, r.z * inv, r.w * inv);
      } else {
        _blendQ.setIdentity();
      }
      const localTranslation = this.convertVMDTranslationToLocal(i, transAcc[i], _blendQ);
      this.runtimeSkeleton.localRotations[i].set(_blendQ);
      this.runtimeSkeleton.localTranslations[i].set(localTranslation);
    }
    const morphCount = morphAcc.length;
    for (let i = 0; i < morphCount; i++) {
      if (morphGen[i] !== gen)
        continue;
      this.runtimeMorph.weights[i] = morphAcc[i];
      this.morphsDirty = true;
    }
  }
  /** One one-shot step: weight envelope from fade-in/out (easeInOut-shaped), the
   *  background entries scaled by 1-w underneath, the one-shot clip at w on top. */
  applyOneShot(deltaTime) {
    const os = this.oneShot;
    if (os === null)
      return;
    os.time += deltaTime;
    const wIn = os.fadeIn > 0 ? Math.min(1, os.time / os.fadeIn) : 1;
    let wOut = 1;
    if (os.cancelling) {
      os.cancelW -= deltaTime / os.fadeOut;
      wOut = Math.max(0, os.cancelW);
    } else if (os.fadeOut > 0) {
      wOut = Math.max(0, Math.min(1, (os.duration - os.time) / os.fadeOut));
    }
    const w = easeInOut(Math.min(wIn, wOut));
    const pool = this.oneShotEntries;
    let n = 0;
    const put = (name, time, weight) => {
      if (pool.length <= n)
        pool.push({ name: "", time: 0, weight: 0 });
      const e = pool[n++];
      e.name = name;
      e.time = time;
      e.weight = weight;
    };
    const bg = 1 - w;
    if (bg > 1e-6) {
      if (this.blendEntries !== null && this.blendEntries.length > 0) {
        for (const e of this.blendEntries)
          put(e.name, e.time, e.weight * bg);
      } else {
        const clip = this.animationState.getCurrentClip();
        const name = this.animationState.getCurrentAnimation();
        if (clip !== null && name !== null && name !== os.name) {
          put(name, this.animationState.getCurrentFrame() / FPS, bg);
        }
      }
    }
    put(os.name, Math.min(os.time, os.duration), w);
    for (let i = n; i < pool.length; i++)
      pool[i].weight = 0;
    this.applyBlendedPose(pool);
    if (os.time >= os.duration || os.cancelling && os.cancelW <= 0) {
      const onEnd = os.onEnd;
      this.oneShot = null;
      onEnd?.();
    }
  }
  /** One crossfade step: advance the outgoing clock (the target's clock lives in
   *  animationState, already ticked by update), shape the weight with easeInOut,
   *  and hand both to the blend sampler. Holds in place while paused. */
  applyCrossfade(deltaTime) {
    const fade = this.crossfade;
    if (fade === null)
      return;
    const playing = this.animationState.getProgress().playing;
    if (playing) {
      fade.elapsed += deltaTime;
      if (fade.fromName !== null) {
        const fromClip = this.animationState.getAnimationClip(fade.fromName);
        if (fromClip && fromClip.frameCount > 0 && Number.isFinite(fromClip.frameCount)) {
          fade.fromFrame += deltaTime * FPS;
          if (fade.fromLoop) {
            while (fade.fromFrame >= fromClip.frameCount)
              fade.fromFrame -= fromClip.frameCount;
          } else if (fade.fromFrame > fromClip.frameCount) {
            fade.fromFrame = fromClip.frameCount;
          }
        } else {
          fade.fromName = null;
        }
      }
    }
    const t = fade.duration > 0 ? Math.min(1, fade.elapsed / fade.duration) : 1;
    const w = easeInOut(t);
    const toName = this.animationState.getCurrentAnimation();
    _fadeEntries[0].name = toName ?? "";
    _fadeEntries[0].time = this.animationState.getCurrentFrame() / FPS;
    _fadeEntries[0].weight = toName !== null ? w : 0;
    _fadeEntries[1].name = fade.fromName ?? "";
    _fadeEntries[1].time = fade.fromFrame / FPS;
    _fadeEntries[1].weight = fade.fromName !== null ? 1 - w : 0;
    this.applyBlendedPose(_fadeEntries);
    if (t >= 1)
      this.crossfade = null;
  }
  // Returns true when morphs changed (vertex buffer may need upload). `ikEnabled`
  // is the host's runtime switch (engine-wide); the clip decides which chains
  // within that. A host driving bones directly — motion capture writing FK
  // rotations every frame with no clip playing — turns it off wholesale, because
  // there is no motion present to carry the per-chain answer.
  update(deltaTime, ikEnabled = true) {
    this.tweenTimeMs += deltaTime * 1e3;
    const tweensChangedMorphs = this.updateTweens();
    const evWatch = this.clipEvents.size > 0 ? this.animationState.getCurrentAnimation() : null;
    const evPrevFrame = evWatch !== null ? this.animationState.getCurrentFrame() : 0;
    this.animationState.update(deltaTime);
    if (!this.clipApplySuspended) {
      if (this.oneShot !== null) {
        this.applyOneShot(deltaTime);
      } else if (this.blendEntries !== null && this.blendEntries.length > 0) {
        this.applyBlendedPose(this.blendEntries);
      } else if (this.crossfade !== null) {
        this.applyCrossfade(deltaTime);
      } else {
        const clip = this.animationState.getCurrentClip();
        if (clip !== null) {
          this.applyPoseFromClip(clip, this.animationState.getCurrentFrame());
          if (evWatch !== null && evWatch === this.animationState.getCurrentAnimation()) {
            this.fireClipEvents(evWatch, evPrevFrame / FPS, this.animationState.getCurrentFrame() / FPS, 1);
          }
        }
      }
    }
    for (const [idx, offset] of this.boneRotationOffsets) {
      const r = this.runtimeSkeleton.localRotations[idx];
      Quat.multiplyInto(r, offset, r);
    }
    const verticesChanged = this.morphsDirty || tweensChangedMorphs;
    if (this.morphsDirty || tweensChangedMorphs) {
      this.applyMorphs();
      this.morphsDirty = false;
    }
    this.computeWorldMatrices();
    if (ikEnabled) {
      this.solveIKChains();
      this.computeWorldMatrices();
    }
    return verticesChanged;
  }
  solveIKChains() {
    const ikSolvers = this.runtimeSkeleton.ikSolvers;
    if (!ikSolvers || ikSolvers.length === 0)
      return;
    const ikChainInfo = this.runtimeSkeleton.ikChainInfo;
    if (!ikChainInfo)
      return;
    let firstSolver = true;
    for (const solver of ikSolvers) {
      if (this.ikDisabled.has(solver.ikBoneIndex))
        continue;
      if (!firstSolver)
        this.computeWorldMatrices();
      firstSolver = false;
      this.ikComputedSet.clear();
      IKSolverSystem.solve(
        [solver],
        // Solve one at a time
        this.skeleton.bones,
        this.runtimeSkeleton.localRotations,
        this.runtimeSkeleton.localTranslations,
        this.runtimeSkeleton.worldMatrices,
        ikChainInfo,
        (boneIndex, applyIK) => {
          this.ikComputedSet.delete(boneIndex);
          this.computeSingleBoneWorldMatrix(boneIndex, applyIK);
        }
      );
    }
  }
  // Add this new method to compute a single bone's world matrix
  // Recursively ensures parents are computed first to avoid using stale parent matrices
  computeSingleBoneWorldMatrix(boneIndex, applyIK) {
    const bones = this.skeleton.bones;
    const localRot = this.runtimeSkeleton.localRotations;
    const localTrans = this.runtimeSkeleton.localTranslations;
    const worldMats = this.runtimeSkeleton.worldMatrices;
    const ikChainInfo = this.runtimeSkeleton.ikChainInfo;
    const b = bones[boneIndex];
    if (this.ikComputedSet.has(boneIndex)) {
      return;
    }
    this.ikComputedSet.add(boneIndex);
    if (b.parentIndex >= 0) {
      this.computeSingleBoneWorldMatrix(b.parentIndex, applyIK);
    }
    const baseRot = localRot[boneIndex];
    let fx = baseRot.x, fy = baseRot.y, fz = baseRot.z, fw = baseRot.w;
    if (applyIK && ikChainInfo) {
      const chainInfo = ikChainInfo[boneIndex];
      if (chainInfo?.ikRotation) {
        const ik = chainInfo.ikRotation;
        const nx = ik.w * fx + ik.x * fw + ik.y * fz - ik.z * fy;
        const ny = ik.w * fy - ik.x * fz + ik.y * fw + ik.z * fx;
        const nz = ik.w * fz + ik.x * fy - ik.y * fx + ik.z * fw;
        const nw = ik.w * fw - ik.x * fx - ik.y * fy - ik.z * fz;
        const len = Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
        const inv = len > 0 ? 1 / len : 0;
        fx = nx * inv;
        fy = ny * inv;
        fz = nz * inv;
        fw = nw * inv;
      }
    }
    let addLocalTx = 0, addLocalTy = 0, addLocalTz = 0;
    const appendParentIdx = b.appendParentIndex;
    const hasAppend = b.appendRotate && appendParentIdx !== void 0 && appendParentIdx >= 0 && appendParentIdx < bones.length;
    if (hasAppend) {
      const ratio = b.appendRatio === void 0 ? 1 : Math.max(-1, Math.min(1, b.appendRatio));
      const hasRatio = Math.abs(ratio) > 1e-6;
      if (hasRatio) {
        if (b.appendRotate) {
          if (appendParentIdx >= 0) {
            this.computeSingleBoneWorldMatrix(appendParentIdx, applyIK);
          }
          const appendRot = localRot[appendParentIdx];
          let ax = appendRot.x, ay = appendRot.y, az = appendRot.z;
          const aw = appendRot.w;
          const absRatio = ratio < 0 ? -ratio : ratio;
          if (ratio < 0) {
            ax = -ax;
            ay = -ay;
            az = -az;
          }
          scratchQuat[0].setXYZW(ax, ay, az, aw);
          scratchQuat[2].setIdentity();
          Quat.slerpInto(scratchQuat[2], scratchQuat[0], absRatio, scratchQuat[1]);
          const sx = scratchQuat[1].x, sy = scratchQuat[1].y, sz = scratchQuat[1].z, sw = scratchQuat[1].w;
          const nx = sw * fx + sx * fw + sy * fz - sz * fy;
          const ny = sw * fy - sx * fz + sy * fw + sz * fx;
          const nz = sw * fz + sx * fy - sy * fx + sz * fw;
          const nw = sw * fw - sx * fx - sy * fy - sz * fz;
          fx = nx;
          fy = ny;
          fz = nz;
          fw = nw;
        }
        if (b.appendMove) {
          const appendTrans = localTrans[appendParentIdx];
          addLocalTx = appendTrans.x * ratio;
          addLocalTy = appendTrans.y * ratio;
          addLocalTz = appendTrans.z * ratio;
        }
      }
    }
    const boneTrans = localTrans[boneIndex];
    const localTx = boneTrans.x + addLocalTx;
    const localTy = boneTrans.y + addLocalTy;
    const localTz = boneTrans.z + addLocalTz;
    const localMVals = scratchMat4Values[0];
    Mat4.localTransformInto(b.bindTranslation[0], b.bindTranslation[1], b.bindTranslation[2], fx, fy, fz, fw, localTx, localTy, localTz, localMVals);
    const worldMat = worldMats[boneIndex];
    if (b.parentIndex >= 0) {
      const parentMat = worldMats[b.parentIndex];
      Mat4.multiplyArrays(parentMat.values, 0, localMVals, 0, worldMat.values, 0);
    } else {
      worldMat.values.set(localMVals);
    }
  }
  computeWorldMatrices() {
    const bones = this.skeleton.bones;
    const localRot = this.runtimeSkeleton.localRotations;
    const localTrans = this.runtimeSkeleton.localTranslations;
    const worldMats = this.runtimeSkeleton.worldMatrices;
    const boneCount = bones.length;
    if (boneCount === 0)
      return;
    const order = this.deformOrder;
    for (let k = 0; k < boneCount; k++) {
      const i = order[k];
      const b = bones[i];
      const boneRot = localRot[i];
      let fx = boneRot.x, fy = boneRot.y, fz = boneRot.z, fw = boneRot.w;
      let addLocalTx = 0, addLocalTy = 0, addLocalTz = 0;
      const appendParentIdx = b.appendParentIndex;
      const hasAppend = b.appendRotate && appendParentIdx !== void 0 && appendParentIdx >= 0 && appendParentIdx < boneCount;
      if (hasAppend) {
        const ratio = b.appendRatio === void 0 ? 1 : Math.max(-1, Math.min(1, b.appendRatio));
        const hasRatio = Math.abs(ratio) > 1e-6;
        if (hasRatio) {
          if (b.appendRotate) {
            const appendRot = localRot[appendParentIdx];
            let ax = appendRot.x, ay = appendRot.y, az = appendRot.z;
            const aw = appendRot.w;
            const absRatio = ratio < 0 ? -ratio : ratio;
            if (ratio < 0) {
              ax = -ax;
              ay = -ay;
              az = -az;
            }
            scratchQuat[0].setXYZW(ax, ay, az, aw);
            scratchQuat[2].setIdentity();
            Quat.slerpInto(scratchQuat[2], scratchQuat[0], absRatio, scratchQuat[1]);
            const sx = scratchQuat[1].x, sy = scratchQuat[1].y, sz = scratchQuat[1].z, sw = scratchQuat[1].w;
            const nx = sw * fx + sx * fw + sy * fz - sz * fy;
            const ny = sw * fy - sx * fz + sy * fw + sz * fx;
            const nz = sw * fz + sx * fy - sy * fx + sz * fw;
            const nw = sw * fw - sx * fx - sy * fy - sz * fz;
            fx = nx;
            fy = ny;
            fz = nz;
            fw = nw;
          }
          if (b.appendMove) {
            const appendTrans = localTrans[appendParentIdx];
            const appendRatio = b.appendRatio ?? 1;
            addLocalTx = appendTrans.x * appendRatio;
            addLocalTy = appendTrans.y * appendRatio;
            addLocalTz = appendTrans.z * appendRatio;
          }
        }
      }
      const boneTrans = localTrans[i];
      const localTx = boneTrans.x + addLocalTx;
      const localTy = boneTrans.y + addLocalTy;
      const localTz = boneTrans.z + addLocalTz;
      const localMVals = scratchMat4Values[0];
      Mat4.localTransformInto(b.bindTranslation[0], b.bindTranslation[1], b.bindTranslation[2], fx, fy, fz, fw, localTx, localTy, localTz, localMVals);
      const worldMat = worldMats[i];
      if (b.parentIndex >= 0) {
        const parentMat = worldMats[b.parentIndex];
        Mat4.multiplyArrays(parentMat.values, 0, localMVals, 0, worldMat.values, 0);
      } else {
        worldMat.values.set(localMVals);
      }
    }
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/types.js
var RigidbodyShape;
(function(RigidbodyShape2) {
  RigidbodyShape2[RigidbodyShape2["Sphere"] = 0] = "Sphere";
  RigidbodyShape2[RigidbodyShape2["Box"] = 1] = "Box";
  RigidbodyShape2[RigidbodyShape2["Capsule"] = 2] = "Capsule";
})(RigidbodyShape || (RigidbodyShape = {}));
var RigidbodyType;
(function(RigidbodyType2) {
  RigidbodyType2[RigidbodyType2["Static"] = 0] = "Static";
  RigidbodyType2[RigidbodyType2["Dynamic"] = 1] = "Dynamic";
  RigidbodyType2[RigidbodyType2["Kinematic"] = 2] = "Kinematic";
})(RigidbodyType || (RigidbodyType = {}));

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/body.js
var RigidBodyStore = class {
  constructor(rigidbodies) {
    this.boneOffsetsReady = false;
    this.collisionPairs = null;
    this.groundIndex = -1;
    const N = rigidbodies.length;
    this.count = N;
    this.positions = new Float32Array(N * 3);
    this.orientations = new Float32Array(N * 4);
    this.linearVelocities = new Float32Array(N * 3);
    this.angularVelocities = new Float32Array(N * 3);
    this.invMass = new Float32Array(N);
    this.invInertiaLocal = new Float32Array(N * 3);
    this.invInertiaWorld = new Float32Array(N * 9);
    this.linearDamping = new Float32Array(N);
    this.angularDamping = new Float32Array(N);
    this.type = new Uint8Array(N);
    this.aligned = new Uint8Array(N);
    this.boneIndex = new Int32Array(N);
    this.bodyOffsetMatrix = new Float32Array(N * 16);
    this.bodyOffsetInverse = new Float32Array(N * 16);
    this.friction = new Float32Array(N);
    this.restitution = new Float32Array(N);
    this.collisionGroup = new Uint16Array(N);
    this.willCollideMask = new Uint16Array(N);
    this.shape = new Uint8Array(N);
    this.size = new Float32Array(N * 3);
    this.aabbMin = new Float32Array(N * 3);
    this.aabbMax = new Float32Array(N * 3);
    for (let i = 0; i < N; i++) {
      const rb = rigidbodies[i];
      const i3 = i * 3;
      const i4 = i * 4;
      this.positions[i3 + 0] = rb.shapePosition.x;
      this.positions[i3 + 1] = rb.shapePosition.y;
      this.positions[i3 + 2] = rb.shapePosition.z;
      const q = Quat.fromEuler(rb.shapeRotation.x, rb.shapeRotation.y, rb.shapeRotation.z);
      this.orientations[i4 + 0] = q.x;
      this.orientations[i4 + 1] = q.y;
      this.orientations[i4 + 2] = q.z;
      this.orientations[i4 + 3] = q.w;
      const dynamic = rb.type === RigidbodyType.Dynamic && rb.mass > 0;
      this.invMass[i] = dynamic ? 1 / rb.mass : 0;
      if (dynamic)
        computeLocalInvInertia(rb, this.invInertiaLocal, i * 3);
      this.linearDamping[i] = rb.linearDamping;
      this.angularDamping[i] = rb.angularDamping;
      this.type[i] = rb.type;
      this.aligned[i] = rb.aligned ? 1 : 0;
      this.boneIndex[i] = rb.boneIndex;
      this.friction[i] = rb.friction;
      this.restitution[i] = rb.restitution;
      this.collisionGroup[i] = 1 << (rb.group & 15);
      this.willCollideMask[i] = rb.collisionMask & 65535;
      this.shape[i] = rb.shape;
      this.size[i * 3 + 0] = rb.size.x;
      this.size[i * 3 + 1] = rb.size.y;
      this.size[i * 3 + 2] = rb.size.z;
    }
  }
  // Refresh I⁻¹_world = R·diag(invInertiaLocal)·Rᵀ for every dynamic body.
  // Called once per substep before constraint setup (orientations are
  // constant during a solve).
  updateInvInertiaWorld() {
    const N = this.count;
    const ori = this.orientations;
    const local = this.invInertiaLocal;
    const W2 = this.invInertiaWorld;
    const invMass = this.invMass;
    for (let i = 0; i < N; i++) {
      if (invMass[i] <= 0)
        continue;
      const i3 = i * 3;
      const i4 = i * 4;
      const i9 = i * 9;
      const qx = ori[i4 + 0], qy = ori[i4 + 1], qz = ori[i4 + 2], qw = ori[i4 + 3];
      const x2 = qx + qx, y2 = qy + qy, z2 = qz + qz;
      const xx = qx * x2, yy = qy * y2, zz = qz * z2;
      const xy = qx * y2, xz = qx * z2, yz = qy * z2;
      const wx = qw * x2, wy = qw * y2, wz = qw * z2;
      const r00 = 1 - (yy + zz), r01 = xy - wz, r02 = xz + wy;
      const r10 = xy + wz, r11 = 1 - (xx + zz), r12 = yz - wx;
      const r20 = xz - wy, r21 = yz + wx, r22 = 1 - (xx + yy);
      const d0 = local[i3 + 0], d1 = local[i3 + 1], d2 = local[i3 + 2];
      const a0 = r00 * d0, a1 = r01 * d1, a2 = r02 * d2;
      const b0 = r10 * d0, b1 = r11 * d1, b2 = r12 * d2;
      const c0 = r20 * d0, c1 = r21 * d1, c2 = r22 * d2;
      const w00 = a0 * r00 + a1 * r01 + a2 * r02;
      const w01 = a0 * r10 + a1 * r11 + a2 * r12;
      const w02 = a0 * r20 + a1 * r21 + a2 * r22;
      const w11 = b0 * r10 + b1 * r11 + b2 * r12;
      const w12 = b0 * r20 + b1 * r21 + b2 * r22;
      const w22 = c0 * r20 + c1 * r21 + c2 * r22;
      W2[i9 + 0] = w00;
      W2[i9 + 1] = w01;
      W2[i9 + 2] = w02;
      W2[i9 + 3] = w01;
      W2[i9 + 4] = w11;
      W2[i9 + 5] = w12;
      W2[i9 + 6] = w02;
      W2[i9 + 7] = w12;
      W2[i9 + 8] = w22;
    }
  }
  // World-space AABBs for every body. Inflated by margin so contacts stay
  // paired across small velocity jitter without recomputing per iteration.
  updateAabbs(margin = 0.5) {
    const N = this.count;
    const pos = this.positions;
    const ori = this.orientations;
    const shapes = this.shape;
    const sz = this.size;
    const minA = this.aabbMin;
    const maxA = this.aabbMax;
    for (let i = 0; i < N; i++) {
      const i3 = i * 3;
      const i4 = i * 4;
      const px = pos[i3 + 0], py = pos[i3 + 1], pz = pos[i3 + 2];
      let hx = 0, hy = 0, hz = 0;
      switch (shapes[i]) {
        case RigidbodyShape.Sphere: {
          const r = sz[i3 + 0];
          hx = hy = hz = r;
          break;
        }
        case RigidbodyShape.Box: {
          const qx = ori[i4 + 0], qy = ori[i4 + 1], qz = ori[i4 + 2], qw = ori[i4 + 3];
          const x2 = qx + qx, y2 = qy + qy, z2 = qz + qz;
          const xx = qx * x2, yy = qy * y2, zz = qz * z2;
          const xy = qx * y2, xz = qx * z2, yz = qy * z2;
          const wx = qw * x2, wy = qw * y2, wz = qw * z2;
          const m00 = Math.abs(1 - (yy + zz)), m01 = Math.abs(xy + wz), m02 = Math.abs(xz - wy);
          const m10 = Math.abs(xy - wz), m11 = Math.abs(1 - (xx + zz)), m12 = Math.abs(yz + wx);
          const m20 = Math.abs(xz + wy), m21 = Math.abs(yz - wx), m22 = Math.abs(1 - (xx + yy));
          const sx = sz[i3 + 0], sy = sz[i3 + 1], szz = sz[i3 + 2];
          hx = m00 * sx + m01 * sy + m02 * szz;
          hy = m10 * sx + m11 * sy + m12 * szz;
          hz = m20 * sx + m21 * sy + m22 * szz;
          break;
        }
        case RigidbodyShape.Capsule: {
          const r = sz[i3 + 0];
          const halfH = sz[i3 + 1] * 0.5;
          const qx = ori[i4 + 0], qy = ori[i4 + 1], qz = ori[i4 + 2], qw = ori[i4 + 3];
          const rx = 2 * (qx * qy - qw * qz);
          const ry = 1 - 2 * (qx * qx + qz * qz);
          const rz = 2 * (qy * qz + qw * qx);
          hx = Math.abs(rx) * halfH + r;
          hy = Math.abs(ry) * halfH + r;
          hz = Math.abs(rz) * halfH + r;
          break;
        }
      }
      minA[i3 + 0] = px - hx - margin;
      minA[i3 + 1] = py - hy - margin;
      minA[i3 + 2] = pz - hz - margin;
      maxA[i3 + 0] = px + hx + margin;
      maxA[i3 + 1] = py + hy + margin;
      maxA[i3 + 2] = pz + hz + margin;
    }
  }
  // Compute bone-coupling matrices once, on the first step. Bodies with
  // boneIndex < 0 get identity offsets.
  computeBoneOffsets(boneInverseBindMatrices) {
    const N = this.count;
    const offsets = this.bodyOffsetMatrix;
    const inverses = this.bodyOffsetInverse;
    const ori = this.orientations;
    const pos = this.positions;
    const boneIdx = this.boneIndex;
    const totalBones = boneInverseBindMatrices.length / 16;
    const shapeWorldBind = _scratchA;
    const offsetMat = _scratchB;
    for (let i = 0; i < N; i++) {
      const dst = i * 16;
      const b = boneIdx[i];
      if (b < 0 || b >= totalBones) {
        identity16(offsets, dst);
        identity16(inverses, dst);
        continue;
      }
      const i3 = i * 3;
      const i4 = i * 4;
      Mat4.fromPositionRotationInto(pos[i3 + 0], pos[i3 + 1], pos[i3 + 2], ori[i4 + 0], ori[i4 + 1], ori[i4 + 2], ori[i4 + 3], shapeWorldBind);
      Mat4.multiplyArrays(boneInverseBindMatrices, b * 16, shapeWorldBind, 0, offsetMat, 0);
      offsets.set(offsetMat, dst);
      const inverseTmp = _scratchC;
      const ok = Mat4.inverseInto(offsetMat, inverseTmp);
      if (ok) {
        inverses.set(inverseTmp, dst);
      } else {
        identity16(inverses, dst);
      }
    }
    this.boneOffsetsReady = true;
  }
  isBoneOffsetsReady() {
    return this.boneOffsetsReady;
  }
  // Pair-filter inputs (invMass, group, mask) are immutable post-construction,
  // so build the candidate-pair list once and reuse every step.
  getCollisionPairs() {
    if (this.collisionPairs !== null)
      return this.collisionPairs;
    const N = this.count;
    const invMass = this.invMass;
    const group = this.collisionGroup;
    const mask = this.willCollideMask;
    const buf = [];
    for (let i = 0; i < N; i++) {
      const gi = group[i];
      const mi = mask[i];
      const dynA = invMass[i] > 0;
      for (let j = i + 1; j < N; j++) {
        if (!dynA && invMass[j] === 0)
          continue;
        if ((mi & group[j]) === 0 || (mask[j] & gi) === 0)
          continue;
        buf.push(i, j);
      }
    }
    this.collisionPairs = new Uint16Array(buf);
    return this.collisionPairs;
  }
};
var _scratchA = new Float32Array(16);
var _scratchB = new Float32Array(16);
var _scratchC = new Float32Array(16);
function computeLocalInvInertia(rb, out, o) {
  const m = rb.mass;
  if (m <= 0)
    return;
  let Ix, Iy, Iz;
  switch (rb.shape) {
    case RigidbodyShape.Sphere: {
      const I = 0.4 * m * rb.size.x * rb.size.x;
      Ix = I;
      Iy = I;
      Iz = I;
      break;
    }
    case RigidbodyShape.Box: {
      const lx2 = 4 * rb.size.x * rb.size.x;
      const ly2 = 4 * rb.size.y * rb.size.y;
      const lz2 = 4 * rb.size.z * rb.size.z;
      Ix = m / 12 * (ly2 + lz2);
      Iy = m / 12 * (lx2 + lz2);
      Iz = m / 12 * (lx2 + ly2);
      break;
    }
    case RigidbodyShape.Capsule: {
      const lx = 2 * rb.size.x;
      const ly = rb.size.y + 2 * rb.size.x;
      const lx2 = lx * lx;
      const ly2 = ly * ly;
      Ix = m / 12 * (ly2 + lx2);
      Iy = m / 12 * (lx2 + lx2);
      Iz = m / 12 * (lx2 + ly2);
      break;
    }
    default: {
      Ix = m;
      Iy = m;
      Iz = m;
    }
  }
  out[o + 0] = Ix > 0 ? 1 / Ix : 0;
  out[o + 1] = Iy > 0 ? 1 / Iy : 0;
  out[o + 2] = Iz > 0 ? 1 / Iz : 0;
}
function identity16(out, offset) {
  out[offset + 0] = 1;
  out[offset + 1] = 0;
  out[offset + 2] = 0;
  out[offset + 3] = 0;
  out[offset + 4] = 0;
  out[offset + 5] = 1;
  out[offset + 6] = 0;
  out[offset + 7] = 0;
  out[offset + 8] = 0;
  out[offset + 9] = 0;
  out[offset + 10] = 1;
  out[offset + 11] = 0;
  out[offset + 12] = 0;
  out[offset + 13] = 0;
  out[offset + 14] = 0;
  out[offset + 15] = 1;
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/constraint.js
var STOP_ERP = 0.45;
function buildConstraints(rigidbodies, joints) {
  const out = [];
  const jointWorld = new Float32Array(16);
  const bodyWorld = new Float32Array(16);
  const bodyInv = new Float32Array(16);
  for (let j = 0; j < joints.length; j++) {
    const joint = joints[j];
    const a = joint.rigidbodyIndexA;
    const b = joint.rigidbodyIndexB;
    if (a < 0 || b < 0 || a >= rigidbodies.length || b >= rigidbodies.length)
      continue;
    if (a === b)
      continue;
    const rbA = rigidbodies[a];
    const rbB = rigidbodies[b];
    const jq = eulerToQuat(joint.rotation.x, joint.rotation.y, joint.rotation.z);
    Mat4.fromPositionRotationInto(joint.position.x, joint.position.y, joint.position.z, jq.x, jq.y, jq.z, jq.w, jointWorld);
    const frameA = new Float32Array(16);
    const frameB = new Float32Array(16);
    if (!buildLocalFrame(rbA, jointWorld, bodyWorld, bodyInv, frameA))
      continue;
    if (!buildLocalFrame(rbB, jointWorld, bodyWorld, bodyInv, frameB))
      continue;
    const linearMin = new Float32Array([joint.positionMin.x, joint.positionMin.y, joint.positionMin.z]);
    const linearMax = new Float32Array([joint.positionMax.x, joint.positionMax.y, joint.positionMax.z]);
    const angularMin = new Float32Array([
      normalizeAngle(joint.rotationMin.x),
      normalizeAngle(joint.rotationMin.y),
      normalizeAngle(joint.rotationMin.z)
    ]);
    const angularMax = new Float32Array([
      normalizeAngle(joint.rotationMax.x),
      normalizeAngle(joint.rotationMax.y),
      normalizeAngle(joint.rotationMax.z)
    ]);
    const springEnabled = new Uint8Array(6);
    const springStiffness = new Float32Array(6);
    springStiffness[0] = joint.springPosition.x;
    springStiffness[1] = joint.springPosition.y;
    springStiffness[2] = joint.springPosition.z;
    springStiffness[3] = joint.springRotation.x;
    springStiffness[4] = joint.springRotation.y;
    springStiffness[5] = joint.springRotation.z;
    for (let i = 0; i < 6; i++)
      springEnabled[i] = springStiffness[i] !== 0 ? 1 : 0;
    out.push({
      bodyA: a,
      bodyB: b,
      frameA,
      frameB,
      linearMin,
      linearMax,
      angularMin,
      angularMax,
      springEnabled,
      springStiffness,
      equilibriumPoint: new Float32Array(6),
      isLoop: false
    });
  }
  const parent = new Int32Array(rigidbodies.length + 1);
  for (let i = 0; i < parent.length; i++)
    parent[i] = i;
  const find = (x) => {
    while (parent[x] !== x) {
      parent[x] = parent[parent[x]];
      x = parent[x];
    }
    return x;
  };
  const world = rigidbodies.length;
  for (let i = 0; i < rigidbodies.length; i++) {
    if (rigidbodies[i].type !== RigidbodyType.Dynamic)
      parent[find(i)] = find(world);
  }
  for (const con of out) {
    const ra = find(con.bodyA);
    const rb = find(con.bodyB);
    if (ra === rb)
      con.isLoop = true;
    else
      parent[ra] = rb;
  }
  return out;
}
function buildLocalFrame(rb, jointWorld, bodyWorld, bodyInv, out) {
  const q = eulerToQuat(rb.shapeRotation.x, rb.shapeRotation.y, rb.shapeRotation.z);
  Mat4.fromPositionRotationInto(rb.shapePosition.x, rb.shapePosition.y, rb.shapePosition.z, q.x, q.y, q.z, q.w, bodyWorld);
  if (!Mat4.inverseInto(bodyWorld, bodyInv))
    return false;
  Mat4.multiplyArrays(bodyInv, 0, jointWorld, 0, out, 0);
  return true;
}
function normalizeAngle(a) {
  const twoPi = Math.PI * 2;
  a = a % twoPi;
  if (a < -Math.PI)
    a += twoPi;
  else if (a > Math.PI)
    a -= twoPi;
  return a;
}
function eulerToQuat(rx, ry, rz) {
  const cx = Math.cos(rx * 0.5), sx = Math.sin(rx * 0.5);
  const cy = Math.cos(ry * 0.5), sy = Math.sin(ry * 0.5);
  const cz = Math.cos(rz * 0.5), sz = Math.sin(rz * 0.5);
  const w = cy * cx * cz + sy * sx * sz;
  const x = cy * sx * cz + sy * cx * sz;
  const y = sy * cx * cz - cy * sx * sz;
  const z = cy * cx * sz - sy * sx * cz;
  const len = Math.hypot(x, y, z, w) || 1;
  const inv = 1 / len;
  return { x: x * inv, y: y * inv, z: z * inv, w: w * inv };
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/solver.js
var BOUNCE_THRESHOLD = 2;
var CONTACT_ERP = 0.2;
var RANDOMIZE_ORDER = true;
var _seed = 0;
function rand2() {
  _seed = 1664525 * _seed + 1013904223 & 4294967295;
  return _seed >>> 0;
}
var _order = new Int32Array(0);
var WARMSTARTING_FACTOR = 0.85;
var RESTING_CONTACT_AGE = 2;
var LINEAR_SLOP = 0;
var SPLIT_IMPULSE = true;
var SPLIT_PENETRATION_THRESHOLD = 0.02;
var _pushLin = new Float32Array(0);
var _pushAng = new Float32Array(0);
var MAX_LINEAR_CORRECTION_VEL = 120;
var MAX_ANGULAR_CORRECTION_VEL = 30;
var LIMIT_SOFTNESS_LINEAR = 0.7;
var LIMIT_SOFTNESS_ANGULAR = 0.5;
var SPRING_DAMPING = 1;
var INFO_ERP = 0.2;
function getMotorFactor(pos, lowLim, uppLim, vel, timeFact) {
  if (lowLim > uppLim)
    return 1;
  if (lowLim === uppLim)
    return 0;
  const deltaMax = vel / timeFact;
  if (deltaMax < 0) {
    if (pos >= lowLim && pos < lowLim - deltaMax)
      return (lowLim - pos) / deltaMax;
    return pos < lowLim ? 0 : 1;
  }
  if (deltaMax > 0) {
    if (pos <= uppLim && pos > uppLim - deltaMax)
      return (uppLim - pos) / deltaMax;
    return pos > uppLim ? 0 : 1;
  }
  return 0;
}
var LOOP_ERP_SCALE = 1;
var GEODESIC_THRESHOLD = 0.5;
var _TA = new Float32Array(16);
var _TB = new Float32Array(16);
var _bodyMatA = new Float32Array(16);
var _bodyMatB = new Float32Array(16);
var _angDiffScratch = new Float32Array(3);
var _quatScratchA = new Float32Array(4);
var _quatScratchB = new Float32Array(4);
function solveConstraints(store, constraints, cache, contacts, dt, iterations, manifolds = null) {
  if (dt <= 0)
    return;
  if (constraints.length === 0 && contacts.count === 0)
    return;
  const invDt = 1 / dt;
  const lv = store.linearVelocities;
  const av = store.angularVelocities;
  const invMass = store.invMass;
  store.updateInvInertiaWorld();
  const W2 = store.invInertiaWorld;
  for (let c = 0; c < constraints.length; c++) {
    setupConstraint(constraints[c], c, cache, store, dt, invDt, iterations);
  }
  for (let ci = 0; ci < contacts.count; ci++) {
    setupContactRow(contacts.get(ci), lv, av, invMass, W2, invDt);
  }
  if (manifolds !== null) {
    for (let ci = 0; ci < contacts.count; ci++) {
      warmStartContact(contacts.get(ci), store, manifolds, lv, av, invMass);
    }
  }
  if (RANDOMIZE_ORDER) {
    _seed = 0;
    if (_order.length < contacts.count)
      _order = new Int32Array(contacts.count);
    for (let i = 0; i < contacts.count; i++)
      _order[i] = i;
  }
  for (let iter = 0; iter < iterations; iter++) {
    if (RANDOMIZE_ORDER) {
      for (let i = 1; i < contacts.count; i++) {
        const j = rand2() % (i + 1);
        const tmp = _order[i];
        _order[i] = _order[j];
        _order[j] = tmp;
      }
    }
    for (let c = 0; c < constraints.length; c++) {
      iterateConstraint(c, cache, lv, av, invMass);
    }
    for (let ci = 0; ci < contacts.count; ci++) {
      iterateContactNormal(contacts.get(RANDOMIZE_ORDER ? _order[ci] : ci), lv, av, invMass);
    }
    for (let ci = 0; ci < contacts.count; ci++) {
      iterateContactFriction(contacts.get(ci), lv, av, invMass);
    }
  }
  if (SPLIT_IMPULSE) {
    const n3 = store.count * 3;
    if (_pushLin.length < n3) {
      _pushLin = new Float32Array(n3);
      _pushAng = new Float32Array(n3);
    } else {
      _pushLin.fill(0, 0, n3);
      _pushAng.fill(0, 0, n3);
    }
    let any = false;
    for (let ci = 0; ci < contacts.count; ci++)
      if (contacts.get(ci).rhsPenetration !== 0) {
        any = true;
        break;
      }
    if (any) {
      if (RANDOMIZE_ORDER) {
        _seed = 0;
        if (_order.length < contacts.count)
          _order = new Int32Array(contacts.count);
        for (let i = 0; i < contacts.count; i++)
          _order[i] = i;
      }
      for (let iter = 0; iter < iterations; iter++) {
        if (RANDOMIZE_ORDER) {
          for (let i = 1; i < contacts.count; i++) {
            const j = rand2() % (i + 1);
            const tmp = _order[i];
            _order[i] = _order[j];
            _order[j] = tmp;
          }
        }
        for (let ci = 0; ci < contacts.count; ci++) {
          resolveSplitPenetration(contacts.get(ci), invMass);
        }
      }
    }
  }
}
function resolveSplitPenetration(c, invMass) {
  if (c.rhsPenetration === 0)
    return;
  const jacInvN = c.jacInvN;
  if (jacInvN <= 0)
    return;
  const imA = invMass[c.bodyA];
  const imB = invMass[c.bodyB];
  if (imA === 0 && imB === 0)
    return;
  const ai = c.bodyA * 3, bi = c.bodyB * 3;
  const nx = c.nx, ny = c.ny, nz = c.nz;
  const rAx = c.rAx, rAy = c.rAy, rAz = c.rAz;
  const rBx = c.rBx, rBy = c.rBy, rBz = c.rBz;
  const vAx = _pushLin[ai + 0] + _pushAng[ai + 1] * rAz - _pushAng[ai + 2] * rAy;
  const vAy = _pushLin[ai + 1] + _pushAng[ai + 2] * rAx - _pushAng[ai + 0] * rAz;
  const vAz = _pushLin[ai + 2] + _pushAng[ai + 0] * rAy - _pushAng[ai + 1] * rAx;
  const vBx = _pushLin[bi + 0] + _pushAng[bi + 1] * rBz - _pushAng[bi + 2] * rBy;
  const vBy = _pushLin[bi + 1] + _pushAng[bi + 2] * rBx - _pushAng[bi + 0] * rBz;
  const vBz = _pushLin[bi + 2] + _pushAng[bi + 0] * rBy - _pushAng[bi + 1] * rBx;
  const relVel = (vBx - vAx) * nx + (vBy - vAy) * ny + (vBz - vAz) * nz;
  let d = (c.rhsPenetration - relVel) * jacInvN;
  const old = c.appliedPushImpulse;
  let sum = old + d;
  if (sum < 0) {
    sum = 0;
    d = -old;
  }
  c.appliedPushImpulse = sum;
  if (d === 0)
    return;
  if (imA > 0) {
    _pushLin[ai + 0] -= d * imA * nx;
    _pushLin[ai + 1] -= d * imA * ny;
    _pushLin[ai + 2] -= d * imA * nz;
    _pushAng[ai + 0] -= d * c.cAxN;
    _pushAng[ai + 1] -= d * c.cAyN;
    _pushAng[ai + 2] -= d * c.cAzN;
  }
  if (imB > 0) {
    _pushLin[bi + 0] += d * imB * nx;
    _pushLin[bi + 1] += d * imB * ny;
    _pushLin[bi + 2] += d * imB * nz;
    _pushAng[bi + 0] += d * c.cBxN;
    _pushAng[bi + 1] += d * c.cByN;
    _pushAng[bi + 2] += d * c.cBzN;
  }
}
function applySplitImpulsePush(store, dt) {
  if (!SPLIT_IMPULSE || _pushLin.length === 0)
    return;
  const pos = store.positions;
  const ori = store.orientations;
  const invMass = store.invMass;
  for (let i = 0; i < store.count; i++) {
    if (invMass[i] <= 0)
      continue;
    const i3 = i * 3, i4 = i * 4;
    const px = _pushLin[i3 + 0], py = _pushLin[i3 + 1], pz = _pushLin[i3 + 2];
    const wx = _pushAng[i3 + 0], wy = _pushAng[i3 + 1], wz = _pushAng[i3 + 2];
    if (px === 0 && py === 0 && pz === 0 && wx === 0 && wy === 0 && wz === 0)
      continue;
    pos[i3 + 0] += px * dt;
    pos[i3 + 1] += py * dt;
    pos[i3 + 2] += pz * dt;
    if (wx !== 0 || wy !== 0 || wz !== 0) {
      const qx = ori[i4 + 0], qy = ori[i4 + 1], qz = ori[i4 + 2], qw = ori[i4 + 3];
      const dx = qw * wx + wy * qz - wz * qy;
      const dy = qw * wy + wz * qx - wx * qz;
      const dz = qw * wz + wx * qy - wy * qx;
      const dw = -(wx * qx + wy * qy + wz * qz);
      const h = 0.5 * dt;
      let nx2 = qx + dx * h, ny2 = qy + dy * h, nz2 = qz + dz * h, nw2 = qw + dw * h;
      const l2 = nx2 * nx2 + ny2 * ny2 + nz2 * nz2 + nw2 * nw2;
      if (l2 > 0) {
        const inv = 1 / Math.sqrt(l2);
        ori[i4 + 0] = nx2 * inv;
        ori[i4 + 1] = ny2 * inv;
        ori[i4 + 2] = nz2 * inv;
        ori[i4 + 3] = nw2 * inv;
      }
    }
  }
}
var F_STRIDE = 108;
var LEVER_A = 0;
var LEVER_B = 3;
var LIN_AXES = 6;
var LIN_CA = 15;
var LIN_CB = 24;
var LIN_JAC = 33;
var LIN_TGT = 36;
var LIN_LIMIT_IMP = 39;
var LIN_SPR_TGT = 42;
var LIN_SPR_MAX = 45;
var LIN_SPR_IMP = 48;
var ANG_AXES = 51;
var ANG_TGT = 60;
var ANG_JAC = 63;
var ANG_SPR_MAX = 66;
var ANG_SPR_IMP = 69;
var ANG_WA = 72;
var ANG_WB = 81;
var ANG_LIM_AXIS = 90;
var ANG_LIM_WA = 93;
var ANG_LIM_WB = 96;
var ANG_PA_TGT = 99;
var ANG_PA_IMP = 102;
var I_STRIDE = 16;
var I_BODY_A = 0;
var I_BODY_B = 1;
var I_SKIP = 2;
var I_LIN_ACT = 3;
var I_LIN_SPR_ACT = 6;
var I_ANG_ACT = 9;
var I_ANG_PA_ACT = 12;
var I_ANG_LIM_ACT = 15;
var SolverCache = class {
  constructor(constraints) {
    const n = constraints.length;
    this.F = new Float32Array(n * F_STRIDE);
    this.I = new Int32Array(n * I_STRIDE);
    this.D = new Float64Array(n * 3);
    for (let i = 0; i < n; i++) {
      this.I[i * I_STRIDE + I_BODY_A] = constraints[i].bodyA;
      this.I[i * I_STRIDE + I_BODY_B] = constraints[i].bodyB;
    }
  }
};
function setupConstraint(con, ci, cache, store, dt, invDt, iterations) {
  const F2 = cache.F;
  const I = cache.I;
  const D = cache.D;
  const base = ci * F_STRIDE;
  const ib = ci * I_STRIDE;
  const db = ci * 3;
  const a = con.bodyA;
  const b = con.bodyB;
  const imA = store.invMass[a];
  const imB = store.invMass[b];
  const W2 = store.invInertiaWorld;
  const a9 = a * 9;
  const b9 = b * 9;
  const skip = imA === 0 && imB === 0;
  I[ib + I_SKIP] = skip ? 1 : 0;
  if (skip)
    return;
  const erpScale = con.isLoop ? LOOP_ERP_SCALE : 1;
  buildBodyMat(store, a, _bodyMatA);
  buildBodyMat(store, b, _bodyMatB);
  Mat4.multiplyArrays(_bodyMatA, 0, con.frameA, 0, _TA, 0);
  Mat4.multiplyArrays(_bodyMatB, 0, con.frameB, 0, _TB, 0);
  const pos = store.positions;
  const ai = a * 3;
  const bi = b * 3;
  const rAx = _TA[12] - pos[ai + 0];
  const rAy = _TA[13] - pos[ai + 1];
  const rAz = _TA[14] - pos[ai + 2];
  const rBx = _TB[12] - pos[bi + 0];
  const rBy = _TB[13] - pos[bi + 1];
  const rBz = _TB[14] - pos[bi + 2];
  const lA = base + LEVER_A;
  const lB = base + LEVER_B;
  F2[lA + 0] = rAx;
  F2[lA + 1] = rAy;
  F2[lA + 2] = rAz;
  F2[lB + 0] = rBx;
  F2[lB + 1] = rBy;
  F2[lB + 2] = rBz;
  const dxw = _TB[12] - _TA[12];
  const dyw = _TB[13] - _TA[13];
  const dzw = _TB[14] - _TA[14];
  const linDiff0 = _TA[0] * dxw + _TA[1] * dyw + _TA[2] * dzw;
  const linDiff1 = _TA[4] * dxw + _TA[5] * dyw + _TA[6] * dzw;
  const linDiff2 = _TA[8] * dxw + _TA[9] * dyw + _TA[10] * dzw;
  const axes = base + LIN_AXES;
  const cA = base + LIN_CA;
  const cB = base + LIN_CB;
  const jac = base + LIN_JAC;
  const tgt = base + LIN_TGT;
  const act = ib + I_LIN_ACT;
  for (let i = 0; i < 3; i++) {
    const o = i * 3;
    const axx = i === 0 ? _TA[0] : i === 1 ? _TA[4] : _TA[8];
    const axy = i === 0 ? _TA[1] : i === 1 ? _TA[5] : _TA[9];
    const axz = i === 0 ? _TA[2] : i === 1 ? _TA[6] : _TA[10];
    F2[axes + o + 0] = axx;
    F2[axes + o + 1] = axy;
    F2[axes + o + 2] = axz;
    const cAx = rAy * axz - rAz * axy;
    const cAy = rAz * axx - rAx * axz;
    const cAz = rAx * axy - rAy * axx;
    const cBx = rBy * axz - rBz * axy;
    const cBy = rBz * axx - rBx * axz;
    const cBz = rBx * axy - rBy * axx;
    const wAx = W2[a9 + 0] * cAx + W2[a9 + 1] * cAy + W2[a9 + 2] * cAz;
    const wAy = W2[a9 + 3] * cAx + W2[a9 + 4] * cAy + W2[a9 + 5] * cAz;
    const wAz = W2[a9 + 6] * cAx + W2[a9 + 7] * cAy + W2[a9 + 8] * cAz;
    const wBx = W2[b9 + 0] * cBx + W2[b9 + 1] * cBy + W2[b9 + 2] * cBz;
    const wBy = W2[b9 + 3] * cBx + W2[b9 + 4] * cBy + W2[b9 + 5] * cBz;
    const wBz = W2[b9 + 6] * cBx + W2[b9 + 7] * cBy + W2[b9 + 8] * cBz;
    F2[cA + o + 0] = wAx;
    F2[cA + o + 1] = wAy;
    F2[cA + o + 2] = wAz;
    F2[cB + o + 0] = wBx;
    F2[cB + o + 1] = wBy;
    F2[cB + o + 2] = wBz;
    const denom = imA + imB + (cAx * wAx + cAy * wAy + cAz * wAz) + (cBx * wBx + cBy * wBy + cBz * wBz);
    F2[jac + i] = denom > 0 ? 1 / denom : 0;
    const lo = con.linearMin[i];
    const hi = con.linearMax[i];
    const curr = i === 0 ? linDiff0 : i === 1 ? linDiff1 : linDiff2;
    let target = 0;
    let active = 0;
    if (lo <= hi) {
      let err2 = 0;
      if (curr < lo)
        err2 = curr - lo;
      else if (curr > hi)
        err2 = curr - hi;
      if (lo === hi)
        active = 1;
      else if (err2 !== 0)
        active = 2;
      if (err2 !== 0) {
        target = -err2 * STOP_ERP * erpScale * invDt;
        if (target > MAX_LINEAR_CORRECTION_VEL)
          target = MAX_LINEAR_CORRECTION_VEL;
        else if (target < -MAX_LINEAR_CORRECTION_VEL)
          target = -MAX_LINEAR_CORRECTION_VEL;
      }
    }
    F2[tgt + i] = target;
    I[act + i] = denom > 0 ? active : 0;
    F2[base + LIN_LIMIT_IMP + i] = 0;
    if (con.springEnabled[i] && denom > 0 && lo !== hi) {
      const k = con.springStiffness[i];
      const serr = curr - con.equilibriumPoint[i];
      const force = serr * k;
      const velFactor = invDt * SPRING_DAMPING / iterations;
      const target2 = -velFactor * force;
      const motFact = getMotorFactor(curr, lo, hi, target2, invDt * INFO_ERP);
      F2[base + LIN_SPR_TGT + i] = motFact * target2;
      F2[base + LIN_SPR_MAX + i] = Math.abs(force) * dt;
      F2[base + LIN_SPR_IMP + i] = 0;
      I[ib + I_LIN_SPR_ACT + i] = 1;
    } else if (!(lo === hi && con.isLoop)) {
      I[ib + I_LIN_SPR_ACT + i] = 0;
    }
  }
  const r00 = _TA[0] * _TB[0] + _TA[1] * _TB[1] + _TA[2] * _TB[2];
  const r01 = _TA[0] * _TB[4] + _TA[1] * _TB[5] + _TA[2] * _TB[6];
  const r10 = _TA[4] * _TB[0] + _TA[5] * _TB[1] + _TA[6] * _TB[2];
  const r11 = _TA[4] * _TB[4] + _TA[5] * _TB[5] + _TA[6] * _TB[6];
  const r20 = _TA[8] * _TB[0] + _TA[9] * _TB[1] + _TA[10] * _TB[2];
  const r21 = _TA[8] * _TB[4] + _TA[9] * _TB[5] + _TA[10] * _TB[6];
  const r22 = _TA[8] * _TB[8] + _TA[9] * _TB[9] + _TA[10] * _TB[10];
  matrixToEulerXYZ(r00, r01, r10, r11, r20, r21, r22, _angDiffScratch);
  const a2x = _TA[8], a2y = _TA[9], a2z = _TA[10];
  const b0x = _TB[0], b0y = _TB[1], b0z = _TB[2];
  let yx = a2y * b0z - a2z * b0y;
  let yy = a2z * b0x - a2x * b0z;
  let yz = a2x * b0y - a2y * b0x;
  let l = Math.hypot(yx, yy, yz);
  if (l > 1e-8) {
    const inv = 1 / l;
    yx *= inv;
    yy *= inv;
    yz *= inv;
  }
  let xx = yy * a2z - yz * a2y;
  let xy = yz * a2x - yx * a2z;
  let xz = yx * a2y - yy * a2x;
  l = Math.hypot(xx, xy, xz);
  if (l > 1e-8) {
    const inv = 1 / l;
    xx *= inv;
    xy *= inv;
    xz *= inv;
  }
  let zx = b0y * yz - b0z * yy;
  let zy = b0z * yx - b0x * yz;
  let zz = b0x * yy - b0y * yx;
  l = Math.hypot(zx, zy, zz);
  if (l > 1e-8) {
    const inv = 1 / l;
    zx *= inv;
    zy *= inv;
    zz *= inv;
  }
  const angAxes = base + ANG_AXES;
  F2[angAxes + 0] = xx;
  F2[angAxes + 1] = xy;
  F2[angAxes + 2] = xz;
  F2[angAxes + 3] = yx;
  F2[angAxes + 4] = yy;
  F2[angAxes + 5] = yz;
  F2[angAxes + 6] = zx;
  F2[angAxes + 7] = zy;
  F2[angAxes + 8] = zz;
  const angJac = base + ANG_JAC;
  const angWAs = base + ANG_WA;
  const angWBs = base + ANG_WB;
  for (let i = 0; i < 3; i++) {
    const o = i * 3;
    const axx = F2[angAxes + o + 0], axy = F2[angAxes + o + 1], axz = F2[angAxes + o + 2];
    const wAx = W2[a9 + 0] * axx + W2[a9 + 1] * axy + W2[a9 + 2] * axz;
    const wAy = W2[a9 + 3] * axx + W2[a9 + 4] * axy + W2[a9 + 5] * axz;
    const wAz = W2[a9 + 6] * axx + W2[a9 + 7] * axy + W2[a9 + 8] * axz;
    const wBx = W2[b9 + 0] * axx + W2[b9 + 1] * axy + W2[b9 + 2] * axz;
    const wBy = W2[b9 + 3] * axx + W2[b9 + 4] * axy + W2[b9 + 5] * axz;
    const wBz = W2[b9 + 6] * axx + W2[b9 + 7] * axy + W2[b9 + 8] * axz;
    F2[angWAs + o + 0] = wAx;
    F2[angWAs + o + 1] = wAy;
    F2[angWAs + o + 2] = wAz;
    F2[angWBs + o + 0] = wBx;
    F2[angWBs + o + 1] = wBy;
    F2[angWBs + o + 2] = wBz;
    const denom = axx * (wAx + wBx) + axy * (wAy + wBy) + axz * (wAz + wBz);
    F2[angJac + i] = denom > 0 ? 1 / denom : 0;
  }
  const angTgt = base + ANG_TGT;
  const angAct = ib + I_ANG_ACT;
  for (let i = 0; i < 3; i++) {
    const idx = i + 3;
    if (con.springEnabled[idx] && F2[angJac + i] > 0 && con.angularMin[i] !== con.angularMax[i]) {
      const k = con.springStiffness[idx];
      const serr = _angDiffScratch[i] - con.equilibriumPoint[idx];
      const force = -serr * k;
      const velFactor = invDt * SPRING_DAMPING / iterations;
      const target = -velFactor * force;
      const motFact = getMotorFactor(_angDiffScratch[i], con.angularMin[i], con.angularMax[i], -target, invDt * INFO_ERP);
      F2[angTgt + i] = motFact * target;
      F2[base + ANG_SPR_MAX + i] = Math.abs(force) * dt;
      I[angAct + i] = 1;
    } else {
      F2[angTgt + i] = 0;
      I[angAct + i] = 0;
    }
    F2[base + ANG_SPR_IMP + i] = 0;
  }
  I[ib + I_ANG_LIM_ACT] = 0;
  I[ib + I_ANG_PA_ACT + 0] = 0;
  I[ib + I_ANG_PA_ACT + 1] = 0;
  I[ib + I_ANG_PA_ACT + 2] = 0;
  if (imA > 0 || imB > 0) {
    const ex = _angDiffScratch[0], ey = _angDiffScratch[1], ez = _angDiffScratch[2];
    let tx = ex, ty = ey, tz = ez;
    if (con.angularMin[0] <= con.angularMax[0])
      tx = ex < con.angularMin[0] ? con.angularMin[0] : ex > con.angularMax[0] ? con.angularMax[0] : ex;
    if (con.angularMin[1] <= con.angularMax[1])
      ty = ey < con.angularMin[1] ? con.angularMin[1] : ey > con.angularMax[1] ? con.angularMax[1] : ey;
    if (con.angularMin[2] <= con.angularMax[2])
      tz = ez < con.angularMin[2] ? con.angularMin[2] : ez > con.angularMax[2] ? con.angularMax[2] : ez;
    const errX = ex - tx, errY = ey - ty, errZ = ez - tz;
    const maxErr = Math.max(Math.abs(errX), Math.abs(errY), Math.abs(errZ));
    if (maxErr > 0 && maxErr < GEODESIC_THRESHOLD) {
      for (let i = 0; i < 3; i++) {
        const err2 = i === 0 ? errX : i === 1 ? errY : errZ;
        F2[base + ANG_PA_IMP + i] = 0;
        if (err2 === 0) {
          I[ib + I_ANG_PA_ACT + i] = 0;
          continue;
        }
        let target = err2 * STOP_ERP * erpScale * invDt;
        if (target > MAX_ANGULAR_CORRECTION_VEL)
          target = MAX_ANGULAR_CORRECTION_VEL;
        else if (target < -MAX_ANGULAR_CORRECTION_VEL)
          target = -MAX_ANGULAR_CORRECTION_VEL;
        F2[base + ANG_PA_TGT + i] = target;
        I[ib + I_ANG_PA_ACT + i] = con.angularMin[i] === con.angularMax[i] ? 1 : 2;
      }
    } else if (maxErr > 0) {
      const bilateral = tx !== ex && con.angularMin[0] === con.angularMax[0] || ty !== ey && con.angularMin[1] === con.angularMax[1] || tz !== ez && con.angularMin[2] === con.angularMax[2];
      eulerXYZQuatInto(ex, ey, ez, _quatScratchA);
      eulerXYZQuatInto(tx, ty, tz, _quatScratchB);
      const ux = _quatScratchA[0], uy = _quatScratchA[1], uz = _quatScratchA[2], uw = _quatScratchA[3];
      const vx = _quatScratchB[0], vy = _quatScratchB[1], vz = _quatScratchB[2], vw = _quatScratchB[3];
      let qex = vw * ux - vx * uw - vy * uz + vz * uy;
      let qey = vw * uy + vx * uz - vy * uw - vz * ux;
      let qez = vw * uz - vx * uy + vy * ux - vz * uw;
      let qew = vw * uw + vx * ux + vy * uy + vz * uz;
      if (qew < 0) {
        qex = -qex;
        qey = -qey;
        qez = -qez;
        qew = -qew;
      }
      const sinHalf = Math.sqrt(qex * qex + qey * qey + qez * qez);
      if (sinHalf > 1e-6) {
        const angle = 2 * Math.atan2(sinHalf, qew);
        const invS = 1 / sinHalf;
        const axx = qex * invS, axy = qey * invS, axz = qez * invS;
        const lim = base + ANG_LIM_AXIS;
        F2[lim + 0] = _TA[0] * axx + _TA[4] * axy + _TA[8] * axz;
        F2[lim + 1] = _TA[1] * axx + _TA[5] * axy + _TA[9] * axz;
        F2[lim + 2] = _TA[2] * axx + _TA[6] * axy + _TA[10] * axz;
        const gWA = base + ANG_LIM_WA;
        const gWB = base + ANG_LIM_WB;
        F2[gWA + 0] = W2[a9 + 0] * F2[lim + 0] + W2[a9 + 1] * F2[lim + 1] + W2[a9 + 2] * F2[lim + 2];
        F2[gWA + 1] = W2[a9 + 3] * F2[lim + 0] + W2[a9 + 4] * F2[lim + 1] + W2[a9 + 5] * F2[lim + 2];
        F2[gWA + 2] = W2[a9 + 6] * F2[lim + 0] + W2[a9 + 7] * F2[lim + 1] + W2[a9 + 8] * F2[lim + 2];
        F2[gWB + 0] = W2[b9 + 0] * F2[lim + 0] + W2[b9 + 1] * F2[lim + 1] + W2[b9 + 2] * F2[lim + 2];
        F2[gWB + 1] = W2[b9 + 3] * F2[lim + 0] + W2[b9 + 4] * F2[lim + 1] + W2[b9 + 5] * F2[lim + 2];
        F2[gWB + 2] = W2[b9 + 6] * F2[lim + 0] + W2[b9 + 7] * F2[lim + 1] + W2[b9 + 8] * F2[lim + 2];
        const gDenom = F2[lim + 0] * (F2[gWA + 0] + F2[gWB + 0]) + F2[lim + 1] * (F2[gWA + 1] + F2[gWB + 1]) + F2[lim + 2] * (F2[gWA + 2] + F2[gWB + 2]);
        D[db + 0] = gDenom > 0 ? 1 / gDenom : 0;
        let target = angle * STOP_ERP * erpScale * invDt;
        if (target > MAX_ANGULAR_CORRECTION_VEL)
          target = MAX_ANGULAR_CORRECTION_VEL;
        D[db + 1] = target;
        I[ib + I_ANG_LIM_ACT] = bilateral ? 1 : 2;
      }
    }
  }
  D[db + 2] = 0;
}
function iterateConstraint(ci, cache, lv, av, invMass) {
  const F2 = cache.F;
  const I = cache.I;
  const D = cache.D;
  const base = ci * F_STRIDE;
  const ib = ci * I_STRIDE;
  const db = ci * 3;
  if (I[ib + I_SKIP] === 1)
    return;
  const a = I[ib + I_BODY_A];
  const b = I[ib + I_BODY_B];
  const ai = a * 3;
  const bi = b * 3;
  const imA = invMass[a];
  const imB = invMass[b];
  const lA = base + LEVER_A;
  const lB = base + LEVER_B;
  const rAx = F2[lA + 0], rAy = F2[lA + 1], rAz = F2[lA + 2];
  const rBx = F2[lB + 0], rBy = F2[lB + 1], rBz = F2[lB + 2];
  const axes = base + LIN_AXES;
  const cA = base + LIN_CA;
  const cB = base + LIN_CB;
  const jac = base + LIN_JAC;
  const tgt = base + LIN_TGT;
  const act = ib + I_LIN_ACT;
  const vAx = lv[ai + 0] + av[ai + 1] * rAz - av[ai + 2] * rAy;
  const vAy = lv[ai + 1] + av[ai + 2] * rAx - av[ai + 0] * rAz;
  const vAz = lv[ai + 2] + av[ai + 0] * rAy - av[ai + 1] * rAx;
  const vBx = lv[bi + 0] + av[bi + 1] * rBz - av[bi + 2] * rBy;
  const vBy = lv[bi + 1] + av[bi + 2] * rBx - av[bi + 0] * rBz;
  const vBz = lv[bi + 2] + av[bi + 0] * rBy - av[bi + 1] * rBx;
  const dvx = vBx - vAx;
  const dvy = vBy - vAy;
  const dvz = vBz - vAz;
  const sprAct = ib + I_LIN_SPR_ACT;
  const sprTgt = base + LIN_SPR_TGT;
  const sprMax = base + LIN_SPR_MAX;
  const sprImp = base + LIN_SPR_IMP;
  const limImp = base + LIN_LIMIT_IMP;
  for (let i = 0; i < 3; i++) {
    if (!I[act + i] && !I[sprAct + i])
      continue;
    const o = i * 3;
    const axx = F2[axes + o + 0], axy = F2[axes + o + 1], axz = F2[axes + o + 2];
    const relVel = dvx * axx + dvy * axy + dvz * axz;
    let j = 0;
    if (I[act + i]) {
      const target = F2[tgt + i];
      let dImp = LIMIT_SOFTNESS_LINEAR * (target - relVel) * F2[jac + i];
      if (I[act + i] === 2) {
        const old = F2[limImp + i];
        let next = old + dImp;
        if (target > 0 ? next < 0 : next > 0)
          next = 0;
        dImp = next - old;
        F2[limImp + i] = next;
      }
      j += dImp;
    }
    if (I[sprAct + i]) {
      const relVelNow = j !== 0 ? relVel + j / F2[jac + i] : relVel;
      let dImp = (F2[sprTgt + i] - relVelNow) * F2[jac + i];
      const maxF = F2[sprMax + i];
      const oldS = F2[sprImp + i];
      let nextS = oldS + dImp;
      if (nextS < -maxF)
        nextS = -maxF;
      else if (nextS > maxF)
        nextS = maxF;
      dImp = nextS - oldS;
      F2[sprImp + i] = nextS;
      j += dImp;
    }
    if (j === 0)
      continue;
    if (imA > 0) {
      lv[ai + 0] -= j * imA * axx;
      lv[ai + 1] -= j * imA * axy;
      lv[ai + 2] -= j * imA * axz;
      av[ai + 0] -= j * F2[cA + o + 0];
      av[ai + 1] -= j * F2[cA + o + 1];
      av[ai + 2] -= j * F2[cA + o + 2];
    }
    if (imB > 0) {
      lv[bi + 0] += j * imB * axx;
      lv[bi + 1] += j * imB * axy;
      lv[bi + 2] += j * imB * axz;
      av[bi + 0] += j * F2[cB + o + 0];
      av[bi + 1] += j * F2[cB + o + 1];
      av[bi + 2] += j * F2[cB + o + 2];
    }
  }
  const angAxes = base + ANG_AXES;
  const angJac = base + ANG_JAC;
  const angWAs = base + ANG_WA;
  const angWBs = base + ANG_WB;
  const angTgt = base + ANG_TGT;
  const angAct = ib + I_ANG_ACT;
  const dax = av[bi + 0] - av[ai + 0];
  const day = av[bi + 1] - av[ai + 1];
  const daz = av[bi + 2] - av[ai + 2];
  const angSprMax = base + ANG_SPR_MAX;
  const angSprImp = base + ANG_SPR_IMP;
  for (let i = 0; i < 3; i++) {
    if (!I[angAct + i])
      continue;
    const o = i * 3;
    const axx = F2[angAxes + o + 0], axy = F2[angAxes + o + 1], axz = F2[angAxes + o + 2];
    const relAv = dax * axx + day * axy + daz * axz;
    let j = (F2[angTgt + i] - relAv) * F2[angJac + i];
    const maxF = F2[angSprMax + i];
    const oldS = F2[angSprImp + i];
    let nextS = oldS + j;
    if (nextS < -maxF)
      nextS = -maxF;
    else if (nextS > maxF)
      nextS = maxF;
    j = nextS - oldS;
    F2[angSprImp + i] = nextS;
    if (j === 0)
      continue;
    if (imA > 0) {
      av[ai + 0] -= j * F2[angWAs + o + 0];
      av[ai + 1] -= j * F2[angWAs + o + 1];
      av[ai + 2] -= j * F2[angWAs + o + 2];
    }
    if (imB > 0) {
      av[bi + 0] += j * F2[angWBs + o + 0];
      av[bi + 1] += j * F2[angWBs + o + 1];
      av[bi + 2] += j * F2[angWBs + o + 2];
    }
  }
  const paAct = ib + I_ANG_PA_ACT;
  if (I[paAct + 0] || I[paAct + 1] || I[paAct + 2]) {
    const paTgt = base + ANG_PA_TGT;
    const paImp = base + ANG_PA_IMP;
    for (let i = 0; i < 3; i++) {
      if (!I[paAct + i])
        continue;
      const o = i * 3;
      const axx = F2[angAxes + o + 0], axy = F2[angAxes + o + 1], axz = F2[angAxes + o + 2];
      const relAv = (av[bi + 0] - av[ai + 0]) * axx + (av[bi + 1] - av[ai + 1]) * axy + (av[bi + 2] - av[ai + 2]) * axz;
      const target = F2[paTgt + i];
      const soft = I[paAct + i] === 2 ? LIMIT_SOFTNESS_ANGULAR : 1;
      let j = soft * (target - relAv) * F2[angJac + i];
      if (I[paAct + i] === 2) {
        const old = F2[paImp + i];
        let next = old + j;
        if (target > 0 ? next < 0 : next > 0)
          next = 0;
        j = next - old;
        F2[paImp + i] = next;
      }
      if (j === 0)
        continue;
      if (imA > 0) {
        av[ai + 0] -= j * F2[angWAs + o + 0];
        av[ai + 1] -= j * F2[angWAs + o + 1];
        av[ai + 2] -= j * F2[angWAs + o + 2];
      }
      if (imB > 0) {
        av[bi + 0] += j * F2[angWBs + o + 0];
        av[bi + 1] += j * F2[angWBs + o + 1];
        av[bi + 2] += j * F2[angWBs + o + 2];
      }
    }
  }
  if (I[ib + I_ANG_LIM_ACT] !== 0) {
    const lim = base + ANG_LIM_AXIS;
    const nx = F2[lim + 0], ny = F2[lim + 1], nz = F2[lim + 2];
    const relAv = (av[bi + 0] - av[ai + 0]) * nx + (av[bi + 1] - av[ai + 1]) * ny + (av[bi + 2] - av[ai + 2]) * nz;
    let j = LIMIT_SOFTNESS_ANGULAR * (D[db + 1] - relAv) * D[db + 0];
    if (I[ib + I_ANG_LIM_ACT] === 2) {
      const old = D[db + 2];
      let next = old + j;
      if (next < 0)
        next = 0;
      j = next - old;
      D[db + 2] = next;
    }
    if (j !== 0) {
      const gWA = base + ANG_LIM_WA;
      const gWB = base + ANG_LIM_WB;
      if (imA > 0) {
        av[ai + 0] -= j * F2[gWA + 0];
        av[ai + 1] -= j * F2[gWA + 1];
        av[ai + 2] -= j * F2[gWA + 2];
      }
      if (imB > 0) {
        av[bi + 0] += j * F2[gWB + 0];
        av[bi + 1] += j * F2[gWB + 1];
        av[bi + 2] += j * F2[gWB + 2];
      }
    }
  }
}
function setupContactRow(c, lv, av, invMass, W2, invDt) {
  const ai = c.bodyA * 3;
  const bi = c.bodyB * 3;
  const a9 = c.bodyA * 9;
  const b9 = c.bodyB * 9;
  const imA = invMass[c.bodyA];
  const imB = invMass[c.bodyB];
  const rAx = c.rAx, rAy = c.rAy, rAz = c.rAz;
  const rBx = c.rBx, rBy = c.rBy, rBz = c.rBz;
  const nx = c.nx, ny = c.ny, nz = c.nz;
  const cAxN = rAy * nz - rAz * ny;
  const cAyN = rAz * nx - rAx * nz;
  const cAzN = rAx * ny - rAy * nx;
  const cBxN = rBy * nz - rBz * ny;
  const cByN = rBz * nx - rBx * nz;
  const cBzN = rBx * ny - rBy * nx;
  const wAxN = W2[a9 + 0] * cAxN + W2[a9 + 1] * cAyN + W2[a9 + 2] * cAzN;
  const wAyN = W2[a9 + 3] * cAxN + W2[a9 + 4] * cAyN + W2[a9 + 5] * cAzN;
  const wAzN = W2[a9 + 6] * cAxN + W2[a9 + 7] * cAyN + W2[a9 + 8] * cAzN;
  const wBxN = W2[b9 + 0] * cBxN + W2[b9 + 1] * cByN + W2[b9 + 2] * cBzN;
  const wByN = W2[b9 + 3] * cBxN + W2[b9 + 4] * cByN + W2[b9 + 5] * cBzN;
  const wBzN = W2[b9 + 6] * cBxN + W2[b9 + 7] * cByN + W2[b9 + 8] * cBzN;
  const denomN = imA + imB + (cAxN * wAxN + cAyN * wAyN + cAzN * wAzN) + (cBxN * wBxN + cByN * wByN + cBzN * wBzN);
  c.cAxN = wAxN;
  c.cAyN = wAyN;
  c.cAzN = wAzN;
  c.cBxN = wBxN;
  c.cByN = wByN;
  c.cBzN = wBzN;
  c.jacInvN = denomN > 0 ? 1 / denomN : 0;
  const vAx = lv[ai + 0] + av[ai + 1] * rAz - av[ai + 2] * rAy;
  const vAy = lv[ai + 1] + av[ai + 2] * rAx - av[ai + 0] * rAz;
  const vAz = lv[ai + 2] + av[ai + 0] * rAy - av[ai + 1] * rAx;
  const vBx = lv[bi + 0] + av[bi + 1] * rBz - av[bi + 2] * rBy;
  const vBy = lv[bi + 1] + av[bi + 2] * rBx - av[bi + 0] * rBz;
  const vBz = lv[bi + 2] + av[bi + 0] * rBy - av[bi + 1] * rBx;
  const dvx = vBx - vAx;
  const dvy = vBy - vAy;
  const dvz = vBz - vAz;
  const relVelN0 = dvx * nx + dvy * ny + dvz * nz;
  c.bounceVel = c.restitution > 0 && relVelN0 < -BOUNCE_THRESHOLD && c.age <= RESTING_CONTACT_AGE ? -c.restitution * relVelN0 : 0;
  const positionalError = (c.depth - LINEAR_SLOP) * CONTACT_ERP * invDt;
  if (SPLIT_IMPULSE && c.depth > SPLIT_PENETRATION_THRESHOLD) {
    c.biasVel = 0;
    c.rhsPenetration = positionalError;
  } else {
    c.biasVel = positionalError;
    c.rhsPenetration = 0;
  }
  let t1x = dvx - nx * relVelN0;
  let t1y = dvy - ny * relVelN0;
  let t1z = dvz - nz * relVelN0;
  let t2x, t2y, t2z;
  const lat2 = t1x * t1x + t1y * t1y + t1z * t1z;
  if (lat2 > 1192092896e-16) {
    const inv = 1 / Math.sqrt(lat2);
    t1x *= inv;
    t1y *= inv;
    t1z *= inv;
    t2x = ny * t1z - nz * t1y;
    t2y = nz * t1x - nx * t1z;
    t2z = nx * t1y - ny * t1x;
  } else {
    if (Math.abs(nz) > 0.7071067811865475) {
      const a = ny * ny + nz * nz;
      const k = 1 / Math.sqrt(a);
      t1x = 0;
      t1y = -nz * k;
      t1z = ny * k;
      t2x = a * k;
      t2y = -nx * t1z;
      t2z = nx * t1y;
    } else {
      const a = nx * nx + ny * ny;
      const k = 1 / Math.sqrt(a);
      t1x = -ny * k;
      t1y = nx * k;
      t1z = 0;
      t2x = -nz * t1y;
      t2y = nz * t1x;
      t2z = a * k;
    }
  }
  c.t1x = t1x;
  c.t1y = t1y;
  c.t1z = t1z;
  c.t2x = t2x;
  c.t2y = t2y;
  c.t2z = t2z;
  const cAxT1 = rAy * t1z - rAz * t1y;
  const cAyT1 = rAz * t1x - rAx * t1z;
  const cAzT1 = rAx * t1y - rAy * t1x;
  const cBxT1 = rBy * t1z - rBz * t1y;
  const cByT1 = rBz * t1x - rBx * t1z;
  const cBzT1 = rBx * t1y - rBy * t1x;
  const wAxT1 = W2[a9 + 0] * cAxT1 + W2[a9 + 1] * cAyT1 + W2[a9 + 2] * cAzT1;
  const wAyT1 = W2[a9 + 3] * cAxT1 + W2[a9 + 4] * cAyT1 + W2[a9 + 5] * cAzT1;
  const wAzT1 = W2[a9 + 6] * cAxT1 + W2[a9 + 7] * cAyT1 + W2[a9 + 8] * cAzT1;
  const wBxT1 = W2[b9 + 0] * cBxT1 + W2[b9 + 1] * cByT1 + W2[b9 + 2] * cBzT1;
  const wByT1 = W2[b9 + 3] * cBxT1 + W2[b9 + 4] * cByT1 + W2[b9 + 5] * cBzT1;
  const wBzT1 = W2[b9 + 6] * cBxT1 + W2[b9 + 7] * cByT1 + W2[b9 + 8] * cBzT1;
  const denomT1 = imA + imB + (cAxT1 * wAxT1 + cAyT1 * wAyT1 + cAzT1 * wAzT1) + (cBxT1 * wBxT1 + cByT1 * wByT1 + cBzT1 * wBzT1);
  c.cAxT1 = wAxT1;
  c.cAyT1 = wAyT1;
  c.cAzT1 = wAzT1;
  c.cBxT1 = wBxT1;
  c.cByT1 = wByT1;
  c.cBzT1 = wBzT1;
  c.jacInvT1 = denomT1 > 0 ? 1 / denomT1 : 0;
  const cAxT2 = rAy * t2z - rAz * t2y;
  const cAyT2 = rAz * t2x - rAx * t2z;
  const cAzT2 = rAx * t2y - rAy * t2x;
  const cBxT2 = rBy * t2z - rBz * t2y;
  const cByT2 = rBz * t2x - rBx * t2z;
  const cBzT2 = rBx * t2y - rBy * t2x;
  const wAxT2 = W2[a9 + 0] * cAxT2 + W2[a9 + 1] * cAyT2 + W2[a9 + 2] * cAzT2;
  const wAyT2 = W2[a9 + 3] * cAxT2 + W2[a9 + 4] * cAyT2 + W2[a9 + 5] * cAzT2;
  const wAzT2 = W2[a9 + 6] * cAxT2 + W2[a9 + 7] * cAyT2 + W2[a9 + 8] * cAzT2;
  const wBxT2 = W2[b9 + 0] * cBxT2 + W2[b9 + 1] * cByT2 + W2[b9 + 2] * cBzT2;
  const wByT2 = W2[b9 + 3] * cBxT2 + W2[b9 + 4] * cByT2 + W2[b9 + 5] * cBzT2;
  const wBzT2 = W2[b9 + 6] * cBxT2 + W2[b9 + 7] * cByT2 + W2[b9 + 8] * cBzT2;
  const denomT2 = imA + imB + (cAxT2 * wAxT2 + cAyT2 * wAyT2 + cAzT2 * wAzT2) + (cBxT2 * wBxT2 + cByT2 * wByT2 + cBzT2 * wBzT2);
  c.cAxT2 = wAxT2;
  c.cAyT2 = wAyT2;
  c.cAzT2 = wAzT2;
  c.cBxT2 = wBxT2;
  c.cByT2 = wByT2;
  c.cBzT2 = wBzT2;
  c.jacInvT2 = denomT2 > 0 ? 1 / denomT2 : 0;
}
function iterateContactNormal(c, lv, av, invMass) {
  const jacInvN = c.jacInvN;
  if (jacInvN <= 0)
    return;
  const imA = invMass[c.bodyA];
  const imB = invMass[c.bodyB];
  if (imA === 0 && imB === 0)
    return;
  const ai = c.bodyA * 3, bi = c.bodyB * 3;
  const rAx = c.rAx, rAy = c.rAy, rAz = c.rAz;
  const rBx = c.rBx, rBy = c.rBy, rBz = c.rBz;
  const nx = c.nx, ny = c.ny, nz = c.nz;
  const vAx = lv[ai + 0] + av[ai + 1] * rAz - av[ai + 2] * rAy;
  const vAy = lv[ai + 1] + av[ai + 2] * rAx - av[ai + 0] * rAz;
  const vAz = lv[ai + 2] + av[ai + 0] * rAy - av[ai + 1] * rAx;
  const vBx = lv[bi + 0] + av[bi + 1] * rBz - av[bi + 2] * rBy;
  const vBy = lv[bi + 1] + av[bi + 2] * rBx - av[bi + 0] * rBz;
  const vBz = lv[bi + 2] + av[bi + 0] * rBy - av[bi + 1] * rBx;
  const relVelN = (vBx - vAx) * nx + (vBy - vAy) * ny + (vBz - vAz) * nz;
  let dImpN = (c.bounceVel + c.biasVel - relVelN) * jacInvN;
  const oldN = c.appliedNormalImpulse;
  let newN = oldN + dImpN;
  if (newN < 0) {
    newN = 0;
    dImpN = -oldN;
  }
  c.appliedNormalImpulse = newN;
  if (dImpN === 0)
    return;
  if (imA > 0) {
    lv[ai + 0] -= dImpN * imA * nx;
    lv[ai + 1] -= dImpN * imA * ny;
    lv[ai + 2] -= dImpN * imA * nz;
    av[ai + 0] -= dImpN * c.cAxN;
    av[ai + 1] -= dImpN * c.cAyN;
    av[ai + 2] -= dImpN * c.cAzN;
  }
  if (imB > 0) {
    lv[bi + 0] += dImpN * imB * nx;
    lv[bi + 1] += dImpN * imB * ny;
    lv[bi + 2] += dImpN * imB * nz;
    av[bi + 0] += dImpN * c.cBxN;
    av[bi + 1] += dImpN * c.cByN;
    av[bi + 2] += dImpN * c.cBzN;
  }
}
function iterateContactFriction(c, lv, av, invMass) {
  const muNormal = c.friction * c.appliedNormalImpulse;
  if (muNormal <= 0)
    return;
  if (c.jacInvT1 <= 0)
    return;
  const imA = invMass[c.bodyA];
  const imB = invMass[c.bodyB];
  if (imA === 0 && imB === 0)
    return;
  const ai = c.bodyA * 3, bi = c.bodyB * 3;
  const rAx = c.rAx, rAy = c.rAy, rAz = c.rAz;
  const rBx = c.rBx, rBy = c.rBy, rBz = c.rBz;
  const vAx = lv[ai + 0] + av[ai + 1] * rAz - av[ai + 2] * rAy;
  const vAy = lv[ai + 1] + av[ai + 2] * rAx - av[ai + 0] * rAz;
  const vAz = lv[ai + 2] + av[ai + 0] * rAy - av[ai + 1] * rAx;
  const vBx = lv[bi + 0] + av[bi + 1] * rBz - av[bi + 2] * rBy;
  const vBy = lv[bi + 1] + av[bi + 2] * rBx - av[bi + 0] * rBz;
  const vBz = lv[bi + 2] + av[bi + 0] * rBy - av[bi + 1] * rBx;
  const dvx = vBx - vAx, dvy = vBy - vAy, dvz = vBz - vAz;
  const relVel = dvx * c.t1x + dvy * c.t1y + dvz * c.t1z;
  let dImp = -relVel * c.jacInvT1;
  const old = c.appliedFrictionImpulse1;
  let next = old + dImp;
  if (next < -muNormal)
    next = -muNormal;
  else if (next > muNormal)
    next = muNormal;
  dImp = next - old;
  c.appliedFrictionImpulse1 = next;
  if (dImp === 0)
    return;
  if (imA > 0) {
    lv[ai + 0] -= dImp * imA * c.t1x;
    lv[ai + 1] -= dImp * imA * c.t1y;
    lv[ai + 2] -= dImp * imA * c.t1z;
    av[ai + 0] -= dImp * c.cAxT1;
    av[ai + 1] -= dImp * c.cAyT1;
    av[ai + 2] -= dImp * c.cAzT1;
  }
  if (imB > 0) {
    lv[bi + 0] += dImp * imB * c.t1x;
    lv[bi + 1] += dImp * imB * c.t1y;
    lv[bi + 2] += dImp * imB * c.t1z;
    av[bi + 0] += dImp * c.cBxT1;
    av[bi + 1] += dImp * c.cByT1;
    av[bi + 2] += dImp * c.cBzT1;
  }
}
function buildBodyMat(store, i, out) {
  const i3 = i * 3, i4 = i * 4;
  Mat4.fromPositionRotationInto(store.positions[i3 + 0], store.positions[i3 + 1], store.positions[i3 + 2], store.orientations[i4 + 0], store.orientations[i4 + 1], store.orientations[i4 + 2], store.orientations[i4 + 3], out);
}
function eulerXYZQuatInto(x, y, z, out) {
  const sx = Math.sin(x * 0.5), cx = Math.cos(x * 0.5);
  const sy = Math.sin(y * 0.5), cy = Math.cos(y * 0.5);
  const sz = Math.sin(z * 0.5), cz = Math.cos(z * 0.5);
  out[0] = sx * cy * cz + cx * sy * sz;
  out[1] = cx * sy * cz - sx * cy * sz;
  out[2] = cx * cy * sz + sx * sy * cz;
  out[3] = cx * cy * cz - sx * sy * sz;
}
function matrixToEulerXYZ(r00, r01, r10, r11, r20, r21, r22, out) {
  if (r20 < 1) {
    if (r20 > -1) {
      out[0] = Math.atan2(-r21, r22);
      out[1] = Math.asin(r20);
      out[2] = Math.atan2(-r10, r00);
    } else {
      out[0] = -Math.atan2(r01, r11);
      out[1] = -Math.PI * 0.5;
      out[2] = 0;
    }
  } else {
    out[0] = Math.atan2(r01, r11);
    out[1] = Math.PI * 0.5;
    out[2] = 0;
  }
}
function warmStartContact(c, store, manifolds, lv, av, invMass) {
  const imA = invMass[c.bodyA];
  const imB = invMass[c.bodyB];
  if (imA === 0 && imB === 0)
    return;
  worldToLocal(store, c.bodyA, c.rAx, c.rAy, c.rAz, _mfA);
  const prev = manifolds.find(c.bodyA, c.bodyB, _mfA[0], _mfA[1], _mfA[2]);
  if (prev === null) {
    c.age = 0;
    return;
  }
  c.age = prev.age + 1;
  const n = prev.normalImpulse * WARMSTARTING_FACTOR;
  const f1 = prev.frictionImpulse1 * WARMSTARTING_FACTOR;
  const f2 = prev.frictionImpulse2 * WARMSTARTING_FACTOR;
  c.appliedNormalImpulse = n;
  c.appliedFrictionImpulse1 = f1;
  c.appliedFrictionImpulse2 = f2;
  applyContactImpulse(c, lv, av, imA, imB, c.nx, c.ny, c.nz, c.cAxN, c.cAyN, c.cAzN, c.cBxN, c.cByN, c.cBzN, n);
  if (c.jacInvT1 > 0)
    applyContactImpulse(c, lv, av, imA, imB, c.t1x, c.t1y, c.t1z, c.cAxT1, c.cAyT1, c.cAzT1, c.cBxT1, c.cByT1, c.cBzT1, f1);
  if (c.jacInvT2 > 0)
    applyContactImpulse(c, lv, av, imA, imB, c.t2x, c.t2y, c.t2z, c.cAxT2, c.cAyT2, c.cAzT2, c.cBxT2, c.cByT2, c.cBzT2, f2);
}
function applyContactImpulse(c, lv, av, imA, imB, dx, dy, dz, cAx, cAy, cAz, cBx, cBy, cBz, j) {
  if (j === 0)
    return;
  const ai = c.bodyA * 3, bi = c.bodyB * 3;
  if (imA > 0) {
    lv[ai + 0] -= j * imA * dx;
    lv[ai + 1] -= j * imA * dy;
    lv[ai + 2] -= j * imA * dz;
    av[ai + 0] -= j * cAx;
    av[ai + 1] -= j * cAy;
    av[ai + 2] -= j * cAz;
  }
  if (imB > 0) {
    lv[bi + 0] += j * imB * dx;
    lv[bi + 1] += j * imB * dy;
    lv[bi + 2] += j * imB * dz;
    av[bi + 0] += j * cBx;
    av[bi + 1] += j * cBy;
    av[bi + 2] += j * cBz;
  }
}
function saveContactImpulses(store, contacts, manifolds) {
  for (let ci = 0; ci < contacts.count; ci++) {
    const c = contacts.get(ci);
    worldToLocal(store, c.bodyA, c.rAx, c.rAy, c.rAz, _mfA);
    worldToLocal(store, c.bodyB, c.rBx, c.rBy, c.rBz, _mfB);
    manifolds.store(c.bodyA, c.bodyB, _mfA[0], _mfA[1], _mfA[2], _mfB[0], _mfB[1], _mfB[2], c.appliedNormalImpulse, c.appliedFrictionImpulse1, c.appliedFrictionImpulse2, c.age);
  }
  manifolds.endStep();
}
var _mfA = new Float32Array(3);
var _mfB = new Float32Array(3);
function worldToLocal(store, i, x, y, z, out) {
  const i4 = i * 4;
  const qx = store.orientations[i4 + 0], qy = store.orientations[i4 + 1];
  const qz = store.orientations[i4 + 2], qw = store.orientations[i4 + 3];
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  out[0] = x - qw * tx + (qy * tz - qz * ty);
  out[1] = y - qw * ty + (qz * tx - qx * tz);
  out[2] = z - qw * tz + (qx * ty - qy * tx);
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/manifold.js
var MAX_POINTS = 4;
var MATCH_DIST_SQ = 0.04 * 0.04;
var ManifoldCache = class _ManifoldCache {
  constructor() {
    this.pairs = /* @__PURE__ */ new Map();
    this.touched = /* @__PURE__ */ new Set();
  }
  static key(a, b) {
    return a < b ? a * 65536 + b : b * 65536 + a;
  }
  /** Look up what this contact point converged to last substep. Returns null
   *  when it is new. */
  find(a, b, lax, lay, laz) {
    const list = this.pairs.get(_ManifoldCache.key(a, b));
    if (list === void 0)
      return null;
    let best = null;
    let bestD = MATCH_DIST_SQ;
    for (let i = 0; i < list.length; i++) {
      const p = list[i];
      const dx = p.lax - lax, dy = p.lay - lay, dz = p.laz - laz;
      const d = dx * dx + dy * dy + dz * dz;
      if (d < bestD) {
        bestD = d;
        best = p;
      }
    }
    return best;
  }
  /** Record what this point converged to, for the next substep to start from. */
  store(a, b, lax, lay, laz, lbx, lby, lbz, normalImpulse, frictionImpulse1, frictionImpulse2, age) {
    const k = _ManifoldCache.key(a, b);
    this.touched.add(k);
    let list = this.pairs.get(k);
    if (list === void 0) {
      list = [];
      this.pairs.set(k, list);
    }
    let best = -1;
    let bestD = MATCH_DIST_SQ;
    for (let i = 0; i < list.length; i++) {
      const p2 = list[i];
      const dx = p2.lax - lax, dy = p2.lay - lay, dz = p2.laz - laz;
      const d = dx * dx + dy * dy + dz * dz;
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    if (best < 0) {
      if (list.length < MAX_POINTS) {
        list.push({ lax, lay, laz, lbx, lby, lbz, normalImpulse, frictionImpulse1, frictionImpulse2, age, seen: true });
        return;
      }
      best = worstAreaIndex(list, lax, lay, laz);
    }
    const p = list[best];
    p.lax = lax;
    p.lay = lay;
    p.laz = laz;
    p.lbx = lbx;
    p.lby = lby;
    p.lbz = lbz;
    p.normalImpulse = normalImpulse;
    p.frictionImpulse1 = frictionImpulse1;
    p.frictionImpulse2 = frictionImpulse2;
    p.age = age;
    p.seen = true;
  }
  /** Drop every point not re-seen this substep, and every pair left empty.
   *  Without this a separated pair keeps handing back a stale impulse. */
  endStep() {
    for (const [k, list] of this.pairs) {
      if (!this.touched.has(k)) {
        this.pairs.delete(k);
        continue;
      }
      let w = 0;
      for (let i = 0; i < list.length; i++) {
        const p = list[i];
        if (!p.seen)
          continue;
        p.seen = false;
        list[w++] = p;
      }
      list.length = w;
      if (w === 0)
        this.pairs.delete(k);
    }
    this.touched.clear();
  }
  clear() {
    this.pairs.clear();
    this.touched.clear();
  }
};
function worstAreaIndex(list, nx, ny, nz) {
  let bestIdx = 0;
  let bestArea = -1;
  for (let drop = 0; drop < list.length; drop++) {
    const pts = [[nx, ny, nz]];
    for (let i = 0; i < list.length; i++)
      if (i !== drop)
        pts.push([list[i].lax, list[i].lay, list[i].laz]);
    if (pts.length < 4)
      continue;
    const d0x = pts[0][0] - pts[2][0], d0y = pts[0][1] - pts[2][1], d0z = pts[0][2] - pts[2][2];
    const d1x = pts[1][0] - pts[3][0], d1y = pts[1][1] - pts[3][1], d1z = pts[1][2] - pts[3][2];
    const cx = d0y * d1z - d0z * d1y;
    const cy = d0z * d1x - d0x * d1z;
    const cz = d0x * d1y - d0y * d1x;
    const area = cx * cx + cy * cy + cz * cz;
    if (area > bestArea) {
      bestArea = area;
      bestIdx = drop;
    }
  }
  return bestIdx;
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/contact.js
var CONTACT_MARGIN = 0.04;
function makeContact() {
  return {
    bodyA: 0,
    bodyB: 0,
    rAx: 0,
    rAy: 0,
    rAz: 0,
    rBx: 0,
    rBy: 0,
    rBz: 0,
    nx: 0,
    ny: 0,
    nz: 0,
    depth: 0,
    friction: 0,
    restitution: 0,
    appliedNormalImpulse: 0,
    appliedFrictionImpulse1: 0,
    appliedFrictionImpulse2: 0,
    cAxN: 0,
    cAyN: 0,
    cAzN: 0,
    cBxN: 0,
    cByN: 0,
    cBzN: 0,
    jacInvN: 0,
    bounceVel: 0,
    age: 0,
    rhsPenetration: 0,
    appliedPushImpulse: 0,
    biasVel: 0,
    t1x: 0,
    t1y: 0,
    t1z: 0,
    cAxT1: 0,
    cAyT1: 0,
    cAzT1: 0,
    cBxT1: 0,
    cByT1: 0,
    cBzT1: 0,
    jacInvT1: 0,
    t2x: 0,
    t2y: 0,
    t2z: 0,
    cAxT2: 0,
    cAyT2: 0,
    cAzT2: 0,
    cBxT2: 0,
    cByT2: 0,
    cBzT2: 0,
    jacInvT2: 0
  };
}
var ContactPool = class {
  constructor() {
    this.pool = [];
    this.count = 0;
  }
  acquire() {
    if (this.count < this.pool.length) {
      const c2 = this.pool[this.count];
      c2.appliedNormalImpulse = 0;
      c2.appliedFrictionImpulse1 = 0;
      c2.appliedFrictionImpulse2 = 0;
      c2.appliedPushImpulse = 0;
      this.count++;
      return c2;
    }
    const c = makeContact();
    this.pool.push(c);
    this.count++;
    return c;
  }
  reset() {
    this.count = 0;
  }
  get(i) {
    return this.pool[i];
  }
};
function combineMaterials(store, a, b, out) {
  out.friction = Math.sqrt(store.friction[a] * store.friction[b]);
  out.restitution = (store.restitution[a] + store.restitution[b]) * 0.5;
}
function aabbOverlap(store, a, b) {
  const a3 = a * 3, b3 = b * 3;
  const minA = store.aabbMin, maxA = store.aabbMax;
  return minA[a3 + 0] <= maxA[b3 + 0] && maxA[a3 + 0] >= minA[b3 + 0] && minA[a3 + 1] <= maxA[b3 + 1] && maxA[a3 + 1] >= minA[b3 + 1] && minA[a3 + 2] <= maxA[b3 + 2] && maxA[a3 + 2] >= minA[b3 + 2];
}
function detectSphereSphere(store, a, b, pool) {
  const ai = a * 3, bi = b * 3;
  const pos = store.positions, sz = store.size;
  const dx = pos[bi + 0] - pos[ai + 0];
  const dy = pos[bi + 1] - pos[ai + 1];
  const dz = pos[bi + 2] - pos[ai + 2];
  const rA = sz[ai + 0];
  const rB = sz[bi + 0];
  const sumR = rA + rB;
  const sumExt = sumR + CONTACT_MARGIN;
  const d2 = dx * dx + dy * dy + dz * dz;
  if (d2 > sumExt * sumExt)
    return;
  const d = Math.sqrt(d2);
  let nx, ny, nz;
  if (d > 1e-6) {
    nx = dx / d;
    ny = dy / d;
    nz = dz / d;
  } else {
    nx = 0;
    ny = 1;
    nz = 0;
  }
  const c = pool.acquire();
  c.bodyA = a;
  c.bodyB = b;
  c.nx = nx;
  c.ny = ny;
  c.nz = nz;
  c.depth = sumR - d;
  c.rAx = nx * rA;
  c.rAy = ny * rA;
  c.rAz = nz * rA;
  c.rBx = -nx * rB;
  c.rBy = -ny * rB;
  c.rBz = -nz * rB;
  combineMaterials(store, a, b, c);
}
function closestPointOnCapsuleSegment(cx, cy, cz, ax, ay, az, halfH, sx, sy, sz, out) {
  const dx = sx - cx, dy = sy - cy, dz = sz - cz;
  let t = dx * ax + dy * ay + dz * az;
  if (t > halfH)
    t = halfH;
  else if (t < -halfH)
    t = -halfH;
  out[0] = cx + ax * t;
  out[1] = cy + ay * t;
  out[2] = cz + az * t;
}
var _capPoint = new Float32Array(3);
var _capPointB = new Float32Array(3);
function capsuleAxis(store, i, out) {
  const i4 = i * 4;
  const qx = store.orientations[i4 + 0];
  const qy = store.orientations[i4 + 1];
  const qz = store.orientations[i4 + 2];
  const qw = store.orientations[i4 + 3];
  out[0] = 2 * (qx * qy - qw * qz);
  out[1] = 1 - 2 * (qx * qx + qz * qz);
  out[2] = 2 * (qy * qz + qw * qx);
}
function detectSphereCapsule(store, a, b, pool) {
  const pos = store.positions, sz = store.size;
  const ai = a * 3, bi = b * 3;
  const sx = pos[ai + 0], sy = pos[ai + 1], sz_ = pos[ai + 2];
  const cx = pos[bi + 0], cy = pos[bi + 1], cz = pos[bi + 2];
  const rA = sz[ai + 0];
  const rB = sz[bi + 0];
  const halfH = sz[bi + 1] * 0.5;
  const axis = _capPoint;
  capsuleAxis(store, b, axis);
  const closest = _capPointB;
  closestPointOnCapsuleSegment(cx, cy, cz, axis[0], axis[1], axis[2], halfH, sx, sy, sz_, closest);
  const dx = closest[0] - sx;
  const dy = closest[1] - sy;
  const dz = closest[2] - sz_;
  const sumR = rA + rB;
  const sumExt = sumR + CONTACT_MARGIN;
  const d2 = dx * dx + dy * dy + dz * dz;
  if (d2 > sumExt * sumExt)
    return;
  const d = Math.sqrt(d2);
  let nx, ny, nz;
  if (d > 1e-6) {
    nx = dx / d;
    ny = dy / d;
    nz = dz / d;
  } else {
    nx = 0;
    ny = 1;
    nz = 0;
  }
  const c = pool.acquire();
  c.bodyA = a;
  c.bodyB = b;
  c.nx = nx;
  c.ny = ny;
  c.nz = nz;
  c.depth = sumR - d;
  c.rAx = nx * rA;
  c.rAy = ny * rA;
  c.rAz = nz * rA;
  c.rBx = closest[0] - nx * rB - cx;
  c.rBy = closest[1] - ny * rB - cy;
  c.rBz = closest[2] - nz * rB - cz;
  combineMaterials(store, a, b, c);
}
var _cpA = new Float32Array(3);
var _cpB = new Float32Array(3);
function closestPointsTwoSegments(p1x, p1y, p1z, q1x, q1y, q1z, p2x, p2y, p2z, q2x, q2y, q2z, outA, outB) {
  const d1x = q1x - p1x, d1y = q1y - p1y, d1z = q1z - p1z;
  const d2x = q2x - p2x, d2y = q2y - p2y, d2z = q2z - p2z;
  const rx = p1x - p2x, ry = p1y - p2y, rz = p1z - p2z;
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;
  let s = 0, t = 0;
  const EPS = 1e-8;
  if (a <= EPS && e <= EPS) {
    outA[0] = p1x;
    outA[1] = p1y;
    outA[2] = p1z;
    outB[0] = p2x;
    outB[1] = p2y;
    outB[2] = p2z;
    return;
  }
  if (a <= EPS) {
    s = 0;
    t = clamp01(f / e);
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= EPS) {
      t = 0;
      s = clamp01(-c / a);
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      if (denom !== 0)
        s = clamp01((b * f - c * e) / denom);
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp01(-c / a);
      } else if (t > 1) {
        t = 1;
        s = clamp01((b - c) / a);
      }
    }
  }
  outA[0] = p1x + d1x * s;
  outA[1] = p1y + d1y * s;
  outA[2] = p1z + d1z * s;
  outB[0] = p2x + d2x * t;
  outB[1] = p2y + d2y * t;
  outB[2] = p2z + d2z * t;
}
function clamp01(x) {
  return x < 0 ? 0 : x > 1 ? 1 : x;
}
function closestPointOnSegment(p1x, p1y, p1z, q1x, q1y, q1z, sx, sy, sz, out) {
  const dx = q1x - p1x, dy = q1y - p1y, dz = q1z - p1z;
  const segLen2 = dx * dx + dy * dy + dz * dz;
  let t = 0;
  if (segLen2 > 1e-8) {
    t = ((sx - p1x) * dx + (sy - p1y) * dy + (sz - p1z) * dz) / segLen2;
    if (t < 0)
      t = 0;
    else if (t > 1)
      t = 1;
  }
  out[0] = p1x + dx * t;
  out[1] = p1y + dy * t;
  out[2] = p1z + dz * t;
}
function emitCapsuleContact(store, a, b, pool, pAx, pAy, pAz, pBx, pBy, pBz, rA, rB, sumR, sumExt, cAx, cAy, cAz, cBx, cBy, cBz) {
  const dx = pBx - pAx, dy = pBy - pAy, dz = pBz - pAz;
  const d2 = dx * dx + dy * dy + dz * dz;
  if (d2 > sumExt * sumExt)
    return;
  const d = Math.sqrt(d2);
  let nx, ny, nz;
  if (d > 1e-6) {
    nx = dx / d;
    ny = dy / d;
    nz = dz / d;
  } else {
    nx = 0;
    ny = 1;
    nz = 0;
  }
  const c = pool.acquire();
  c.bodyA = a;
  c.bodyB = b;
  c.nx = nx;
  c.ny = ny;
  c.nz = nz;
  c.depth = sumR - d;
  c.rAx = pAx + nx * rA - cAx;
  c.rAy = pAy + ny * rA - cAy;
  c.rAz = pAz + nz * rA - cAz;
  c.rBx = pBx - nx * rB - cBx;
  c.rBy = pBy - ny * rB - cBy;
  c.rBz = pBz - nz * rB - cBz;
  combineMaterials(store, a, b, c);
}
function detectCapsuleCapsule(store, a, b, pool) {
  const pos = store.positions, sz = store.size;
  const ai = a * 3, bi = b * 3;
  const cAx = pos[ai + 0], cAy = pos[ai + 1], cAz = pos[ai + 2];
  const cBx = pos[bi + 0], cBy = pos[bi + 1], cBz = pos[bi + 2];
  const rA = sz[ai + 0], hA = sz[ai + 1] * 0.5;
  const rB = sz[bi + 0], hB = sz[bi + 1] * 0.5;
  const aAx = _capPoint;
  const aBx = _capPointB;
  capsuleAxis(store, a, aAx);
  capsuleAxis(store, b, aBx);
  const p1x = cAx - aAx[0] * hA, p1y = cAy - aAx[1] * hA, p1z = cAz - aAx[2] * hA;
  const q1x = cAx + aAx[0] * hA, q1y = cAy + aAx[1] * hA, q1z = cAz + aAx[2] * hA;
  const p2x = cBx - aBx[0] * hB, p2y = cBy - aBx[1] * hB, p2z = cBz - aBx[2] * hB;
  const q2x = cBx + aBx[0] * hB, q2y = cBy + aBx[1] * hB, q2z = cBz + aBx[2] * hB;
  const sumR = rA + rB;
  const sumExt = sumR + CONTACT_MARGIN;
  closestPointsTwoSegments(p1x, p1y, p1z, q1x, q1y, q1z, p2x, p2y, p2z, q2x, q2y, q2z, _cpA, _cpB);
  emitCapsuleContact(store, a, b, pool, _cpA[0], _cpA[1], _cpA[2], _cpB[0], _cpB[1], _cpB[2], rA, rB, sumR, sumExt, cAx, cAy, cAz, cBx, cBy, cBz);
  const cosA = Math.abs(aAx[0] * aBx[0] + aAx[1] * aBx[1] + aAx[2] * aBx[2]);
  if (cosA > 0.9) {
    closestPointOnSegment(p2x, p2y, p2z, q2x, q2y, q2z, p1x, p1y, p1z, _cpB);
    emitCapsuleContact(store, a, b, pool, p1x, p1y, p1z, _cpB[0], _cpB[1], _cpB[2], rA, rB, sumR, sumExt, cAx, cAy, cAz, cBx, cBy, cBz);
    closestPointOnSegment(p2x, p2y, p2z, q2x, q2y, q2z, q1x, q1y, q1z, _cpB);
    emitCapsuleContact(store, a, b, pool, q1x, q1y, q1z, _cpB[0], _cpB[1], _cpB[2], rA, rB, sumR, sumExt, cAx, cAy, cAz, cBx, cBy, cBz);
  }
}
var _localPt = new Float32Array(3);
var _rot = new Float32Array(9);
function loadBodyRot(store, i) {
  const i4 = i * 4;
  const qx = store.orientations[i4 + 0];
  const qy = store.orientations[i4 + 1];
  const qz = store.orientations[i4 + 2];
  const qw = store.orientations[i4 + 3];
  const x2 = qx + qx, y2 = qy + qy, z2 = qz + qz;
  const xx = qx * x2, yy = qy * y2, zz = qz * z2;
  const xy = qx * y2, xz = qx * z2, yz = qy * z2;
  const wx = qw * x2, wy = qw * y2, wz = qw * z2;
  _rot[0] = 1 - (yy + zz);
  _rot[1] = xy - wz;
  _rot[2] = xz + wy;
  _rot[3] = xy + wz;
  _rot[4] = 1 - (xx + zz);
  _rot[5] = yz - wx;
  _rot[6] = xz - wy;
  _rot[7] = yz + wx;
  _rot[8] = 1 - (xx + yy);
}
function worldToBodyLocal(store, i, px, py, pz, out) {
  const i3 = i * 3;
  const dx = px - store.positions[i3 + 0];
  const dy = py - store.positions[i3 + 1];
  const dz = pz - store.positions[i3 + 2];
  loadBodyRot(store, i);
  out[0] = _rot[0] * dx + _rot[3] * dy + _rot[6] * dz;
  out[1] = _rot[1] * dx + _rot[4] * dy + _rot[7] * dz;
  out[2] = _rot[2] * dx + _rot[5] * dy + _rot[8] * dz;
}
function bodyLocalToWorldDir(store, i, lx, ly, lz, out) {
  loadBodyRot(store, i);
  out[0] = _rot[0] * lx + _rot[1] * ly + _rot[2] * lz;
  out[1] = _rot[3] * lx + _rot[4] * ly + _rot[5] * lz;
  out[2] = _rot[6] * lx + _rot[7] * ly + _rot[8] * lz;
}
function detectSphereBox(store, a, b, pool) {
  const ai = a * 3, bi = b * 3;
  const sx = store.positions[ai + 0];
  const sy = store.positions[ai + 1];
  const sz_ = store.positions[ai + 2];
  const rA = store.size[ai + 0];
  const hx = store.size[bi + 0];
  const hy = store.size[bi + 1];
  const hz = store.size[bi + 2];
  worldToBodyLocal(store, b, sx, sy, sz_, _localPt);
  const lx = _localPt[0], ly = _localPt[1], lz = _localPt[2];
  let qx = lx, qy = ly, qz = lz;
  if (qx > hx)
    qx = hx;
  else if (qx < -hx)
    qx = -hx;
  if (qy > hy)
    qy = hy;
  else if (qy < -hy)
    qy = -hy;
  if (qz > hz)
    qz = hz;
  else if (qz < -hz)
    qz = -hz;
  let dx = lx - qx, dy = ly - qy, dz = lz - qz;
  let d2 = dx * dx + dy * dy + dz * dz;
  let nLocalX, nLocalY, nLocalZ;
  let depth;
  const rExt = rA + CONTACT_MARGIN;
  if (d2 > rExt * rExt)
    return;
  if (d2 > 1e-12) {
    const d = Math.sqrt(d2);
    nLocalX = dx / d;
    nLocalY = dy / d;
    nLocalZ = dz / d;
    depth = rA - d;
  } else {
    const px = hx - Math.abs(lx), py = hy - Math.abs(ly), pz = hz - Math.abs(lz);
    if (px < py && px < pz) {
      nLocalX = lx > 0 ? 1 : -1;
      nLocalY = 0;
      nLocalZ = 0;
      depth = rA + px;
      qx = lx > 0 ? hx : -hx;
      qy = ly;
      qz = lz;
    } else if (py < pz) {
      nLocalX = 0;
      nLocalY = ly > 0 ? 1 : -1;
      nLocalZ = 0;
      depth = rA + py;
      qx = lx;
      qy = ly > 0 ? hy : -hy;
      qz = lz;
    } else {
      nLocalX = 0;
      nLocalY = 0;
      nLocalZ = lz > 0 ? 1 : -1;
      depth = rA + pz;
      qx = lx;
      qy = ly;
      qz = lz > 0 ? hz : -hz;
    }
  }
  const out = _capPoint;
  bodyLocalToWorldDir(store, b, -nLocalX, -nLocalY, -nLocalZ, out);
  const nx = out[0], ny = out[1], nz = out[2];
  const bp = _capPointB;
  bodyLocalToWorldDir(store, b, qx, qy, qz, bp);
  const bpx = bp[0] + store.positions[bi + 0];
  const bpy = bp[1] + store.positions[bi + 1];
  const bpz = bp[2] + store.positions[bi + 2];
  const c = pool.acquire();
  c.bodyA = a;
  c.bodyB = b;
  c.nx = nx;
  c.ny = ny;
  c.nz = nz;
  c.depth = depth;
  c.rAx = nx * rA;
  c.rAy = ny * rA;
  c.rAz = nz * rA;
  c.rBx = bpx - store.positions[bi + 0];
  c.rBy = bpy - store.positions[bi + 1];
  c.rBz = bpz - store.positions[bi + 2];
  combineMaterials(store, a, b, c);
}
function detectCapsuleBox(store, a, b, pool) {
  const pos = store.positions, sz = store.size;
  const ai = a * 3, bi = b * 3;
  const cx = pos[ai + 0], cy = pos[ai + 1], cz = pos[ai + 2];
  const rA = sz[ai + 0];
  const hA = sz[ai + 1] * 0.5;
  const ax = _capPoint;
  capsuleAxis(store, a, ax);
  const p1wx = cx - ax[0] * hA, p1wy = cy - ax[1] * hA, p1wz = cz - ax[2] * hA;
  const p2wx = cx + ax[0] * hA, p2wy = cy + ax[1] * hA, p2wz = cz + ax[2] * hA;
  worldToBodyLocal(store, b, p1wx, p1wy, p1wz, _localPt);
  const p1lx = _localPt[0], p1ly = _localPt[1], p1lz = _localPt[2];
  worldToBodyLocal(store, b, p2wx, p2wy, p2wz, _localPt);
  const p2lx = _localPt[0], p2ly = _localPt[1], p2lz = _localPt[2];
  const hx = sz[bi + 0], hy = sz[bi + 1], hz = sz[bi + 2];
  let t = 0.5;
  for (let iter = 0; iter < 4; iter++) {
    const px = p1lx + (p2lx - p1lx) * t;
    const py = p1ly + (p2ly - p1ly) * t;
    const pz = p1lz + (p2lz - p1lz) * t;
    let qx = px, qy = py, qz = pz;
    if (qx > hx)
      qx = hx;
    else if (qx < -hx)
      qx = -hx;
    if (qy > hy)
      qy = hy;
    else if (qy < -hy)
      qy = -hy;
    if (qz > hz)
      qz = hz;
    else if (qz < -hz)
      qz = -hz;
    const dx = p2lx - p1lx, dy = p2ly - p1ly, dz = p2lz - p1lz;
    const segLen2 = dx * dx + dy * dy + dz * dz;
    if (segLen2 < 1e-8)
      break;
    t = ((qx - p1lx) * dx + (qy - p1ly) * dy + (qz - p1lz) * dz) / segLen2;
    if (t < 0) {
      t = 0;
      break;
    }
    if (t > 1) {
      t = 1;
      break;
    }
  }
  let bestDepth = -Infinity;
  let bestNX = 0, bestNY = 0, bestNZ = 0;
  let bestRAX = 0, bestRAY = 0, bestRAZ = 0;
  let bestRBX = 0, bestRBY = 0, bestRBZ = 0;
  let found = false;
  const samples = [t, 0, 1];
  for (const s of samples) {
    const sx = p1wx + (p2wx - p1wx) * s;
    const sy = p1wy + (p2wy - p1wy) * s;
    const sz_ = p1wz + (p2wz - p1wz) * s;
    worldToBodyLocal(store, b, sx, sy, sz_, _localPt);
    const lx = _localPt[0], ly = _localPt[1], lz = _localPt[2];
    let qx = lx, qy = ly, qz = lz;
    if (qx > hx)
      qx = hx;
    else if (qx < -hx)
      qx = -hx;
    if (qy > hy)
      qy = hy;
    else if (qy < -hy)
      qy = -hy;
    if (qz > hz)
      qz = hz;
    else if (qz < -hz)
      qz = -hz;
    const dx = lx - qx, dy = ly - qy, dz = lz - qz;
    const d2 = dx * dx + dy * dy + dz * dz;
    const rExt = rA + CONTACT_MARGIN;
    if (d2 > rExt * rExt)
      continue;
    let nLocalX = 0, nLocalY = 0, nLocalZ = 0;
    let depth;
    if (d2 > 1e-12) {
      const d = Math.sqrt(d2);
      nLocalX = dx / d;
      nLocalY = dy / d;
      nLocalZ = dz / d;
      depth = rA - d;
    } else {
      const px = hx - Math.abs(lx), py = hy - Math.abs(ly), pz = hz - Math.abs(lz);
      if (px < py && px < pz) {
        nLocalX = lx > 0 ? 1 : -1;
        depth = rA + px;
        qx = lx > 0 ? hx : -hx;
        qy = ly;
        qz = lz;
      } else if (py < pz) {
        nLocalY = ly > 0 ? 1 : -1;
        depth = rA + py;
        qx = lx;
        qy = ly > 0 ? hy : -hy;
        qz = lz;
      } else {
        nLocalZ = lz > 0 ? 1 : -1;
        depth = rA + pz;
        qx = lx;
        qy = ly;
        qz = lz > 0 ? hz : -hz;
      }
    }
    if (depth <= bestDepth)
      continue;
    bestDepth = depth;
    found = true;
    const dirOut = _localPt;
    bodyLocalToWorldDir(store, b, -nLocalX, -nLocalY, -nLocalZ, dirOut);
    bestNX = dirOut[0];
    bestNY = dirOut[1];
    bestNZ = dirOut[2];
    const bpOut = _localPt;
    bodyLocalToWorldDir(store, b, qx, qy, qz, bpOut);
    const bpx = bpOut[0] + pos[bi + 0];
    const bpy = bpOut[1] + pos[bi + 1];
    const bpz = bpOut[2] + pos[bi + 2];
    bestRAX = sx + bestNX * rA - cx;
    bestRAY = sy + bestNY * rA - cy;
    bestRAZ = sz_ + bestNZ * rA - cz;
    bestRBX = bpx - pos[bi + 0];
    bestRBY = bpy - pos[bi + 1];
    bestRBZ = bpz - pos[bi + 2];
  }
  if (!found)
    return;
  const c = pool.acquire();
  c.bodyA = a;
  c.bodyB = b;
  c.nx = bestNX;
  c.ny = bestNY;
  c.nz = bestNZ;
  c.depth = bestDepth;
  c.rAx = bestRAX;
  c.rAy = bestRAY;
  c.rAz = bestRAZ;
  c.rBx = bestRBX;
  c.rBy = bestRBY;
  c.rBz = bestRBZ;
  combineMaterials(store, a, b, c);
}
var _bbBax = new Float32Array(9);
var _bbC = new Float32Array(3);
var _bbAxis = new Float32Array(3);
var _bbClip = new Float32Array(24);
var _bbClip2 = new Float32Array(24);
var _bbDepth = new Float32Array(8);
var _bbTmp = new Float32Array(3);
var _bbIdent = new Float32Array([1, 0, 0, 0, 1, 0, 0, 0, 1]);
var _bbRefH = new Float32Array(3);
var _bbIncH = new Float32Array(3);
var _bbPA = new Float32Array(3);
var _bbHA = new Float32Array(3);
var _bbHB = new Float32Array(3);
var EDGE_AXIS_BIAS = 1.05;
function detectBoxBox(store, a, b, pool) {
  const ai = a * 3, bi = b * 3;
  const sz = store.size;
  const hAx = sz[ai + 0], hAy = sz[ai + 1], hAz = sz[ai + 2];
  const hBx = sz[bi + 0], hBy = sz[bi + 1], hBz = sz[bi + 2];
  worldToBodyLocal(store, a, store.positions[bi + 0], store.positions[bi + 1], store.positions[bi + 2], _bbC);
  const cx = _bbC[0], cy = _bbC[1], cz = _bbC[2];
  loadBodyRot(store, b);
  const b00 = _rot[0], b01 = _rot[1], b02 = _rot[2];
  const b10 = _rot[3], b11 = _rot[4], b12 = _rot[5];
  const b20 = _rot[6], b21 = _rot[7], b22 = _rot[8];
  loadBodyRot(store, a);
  const a00 = _rot[0], a01 = _rot[1], a02 = _rot[2];
  const a10 = _rot[3], a11 = _rot[4], a12 = _rot[5];
  const a20 = _rot[6], a21 = _rot[7], a22 = _rot[8];
  for (let j = 0; j < 3; j++) {
    const wx = j === 0 ? b00 : j === 1 ? b01 : b02;
    const wy = j === 0 ? b10 : j === 1 ? b11 : b12;
    const wz = j === 0 ? b20 : j === 1 ? b21 : b22;
    _bbBax[j * 3 + 0] = a00 * wx + a10 * wy + a20 * wz;
    _bbBax[j * 3 + 1] = a01 * wx + a11 * wy + a21 * wz;
    _bbBax[j * 3 + 2] = a02 * wx + a12 * wy + a22 * wz;
  }
  let bestOverlap = Infinity;
  let bestAxis = -1;
  let bestNx = 0, bestNy = 0, bestNz = 0;
  const test = (nx, ny, nz, id, scale) => {
    const len2 = nx * nx + ny * ny + nz * nz;
    if (len2 < 1e-12)
      return true;
    const inv = 1 / Math.sqrt(len2);
    const ux = nx * inv, uy = ny * inv, uz = nz * inv;
    const projA = hAx * Math.abs(ux) + hAy * Math.abs(uy) + hAz * Math.abs(uz);
    const projB = hBx * Math.abs(ux * _bbBax[0] + uy * _bbBax[1] + uz * _bbBax[2]) + hBy * Math.abs(ux * _bbBax[3] + uy * _bbBax[4] + uz * _bbBax[5]) + hBz * Math.abs(ux * _bbBax[6] + uy * _bbBax[7] + uz * _bbBax[8]);
    const dist = Math.abs(ux * cx + uy * cy + uz * cz);
    const overlap = projA + projB - dist;
    if (overlap < -CONTACT_MARGIN)
      return false;
    if (overlap * scale < bestOverlap) {
      bestOverlap = overlap * scale;
      bestAxis = id;
      bestNx = ux;
      bestNy = uy;
      bestNz = uz;
    }
    return true;
  };
  if (!test(1, 0, 0, 0, 1))
    return;
  if (!test(0, 1, 0, 1, 1))
    return;
  if (!test(0, 0, 1, 2, 1))
    return;
  for (let j = 0; j < 3; j++) {
    if (!test(_bbBax[j * 3 + 0], _bbBax[j * 3 + 1], _bbBax[j * 3 + 2], 3 + j, 1))
      return;
  }
  for (let i = 0; i < 3; i++) {
    const axi = i === 0 ? 1 : 0, ayi = i === 1 ? 1 : 0, azi = i === 2 ? 1 : 0;
    for (let j = 0; j < 3; j++) {
      const bx = _bbBax[j * 3 + 0], by = _bbBax[j * 3 + 1], bz = _bbBax[j * 3 + 2];
      if (!test(ayi * bz - azi * by, azi * bx - axi * bz, axi * by - ayi * bx, 6 + i * 3 + j, EDGE_AXIS_BIAS))
        return;
    }
  }
  if (bestAxis < 0)
    return;
  if (bestNx * cx + bestNy * cy + bestNz * cz < 0) {
    bestNx = -bestNx;
    bestNy = -bestNy;
    bestNz = -bestNz;
  }
  _bbAxis[0] = bestNx;
  _bbAxis[1] = bestNy;
  _bbAxis[2] = bestNz;
  if (bestAxis >= 6) {
    emitBoxEdgeContact(store, a, b, bestOverlap / EDGE_AXIS_BIAS, (bestAxis - 6) / 3 | 0, (bestAxis - 6) % 3, hAx, hAy, hAz, hBx, hBy, hBz, cx, cy, cz, pool);
    return;
  }
  emitBoxFaceManifold(store, a, b, bestAxis, hAx, hAy, hAz, hBx, hBy, hBz, cx, cy, cz, pool);
}
function emitBoxContact(store, a, b, lx, ly, lz, depth, pool) {
  const ai = a * 3, bi = b * 3;
  bodyLocalToWorldDir(store, a, lx, ly, lz, _bbTmp);
  const wx = _bbTmp[0] + store.positions[ai + 0];
  const wy = _bbTmp[1] + store.positions[ai + 1];
  const wz = _bbTmp[2] + store.positions[ai + 2];
  bodyLocalToWorldDir(store, a, _bbAxis[0], _bbAxis[1], _bbAxis[2], _bbTmp);
  const c = pool.acquire();
  c.bodyA = a;
  c.bodyB = b;
  c.nx = _bbTmp[0];
  c.ny = _bbTmp[1];
  c.nz = _bbTmp[2];
  c.depth = depth;
  c.rAx = wx - store.positions[ai + 0];
  c.rAy = wy - store.positions[ai + 1];
  c.rAz = wz - store.positions[ai + 2];
  c.rBx = wx - store.positions[bi + 0];
  c.rBy = wy - store.positions[bi + 1];
  c.rBz = wz - store.positions[bi + 2];
  combineMaterials(store, a, b, c);
}
function clipPolyByPlane(src, n, tx, ty, tz, offset, dst) {
  let out = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const px = src[i * 3], py = src[i * 3 + 1], pz = src[i * 3 + 2];
    const qx = src[j * 3], qy = src[j * 3 + 1], qz = src[j * 3 + 2];
    const dp = px * tx + py * ty + pz * tz - offset;
    const dq = qx * tx + qy * ty + qz * tz - offset;
    if (dp <= 0) {
      dst[out * 3] = px;
      dst[out * 3 + 1] = py;
      dst[out * 3 + 2] = pz;
      out++;
    }
    if (dp < 0 && dq > 0 || dp > 0 && dq < 0) {
      const den = dp - dq;
      if (Math.abs(den) > 1e-12 && out < 8) {
        const s = dp / den;
        dst[out * 3] = px + (qx - px) * s;
        dst[out * 3 + 1] = py + (qy - py) * s;
        dst[out * 3 + 2] = pz + (qz - pz) * s;
        out++;
      }
    }
    if (out >= 8)
      break;
  }
  return out;
}
function emitBoxFaceManifold(store, a, b, bestAxis, hAx, hAy, hAz, hBx, hBy, hBz, cx, cy, cz, pool) {
  const refIsA = bestAxis < 3;
  const refAxisIdx = refIsA ? bestAxis : bestAxis - 3;
  const refAx = refIsA ? _bbIdent : _bbBax;
  const incAx = refIsA ? _bbBax : _bbIdent;
  const refH = _bbRefH, incH = _bbIncH;
  refH[0] = refIsA ? hAx : hBx;
  refH[1] = refIsA ? hAy : hBy;
  refH[2] = refIsA ? hAz : hBz;
  incH[0] = refIsA ? hBx : hAx;
  incH[1] = refIsA ? hBy : hAy;
  incH[2] = refIsA ? hBz : hAz;
  const refCx = refIsA ? 0 : cx, refCy = refIsA ? 0 : cy, refCz = refIsA ? 0 : cz;
  const incCx = refIsA ? cx : 0, incCy = refIsA ? cy : 0, incCz = refIsA ? cz : 0;
  const sgn = refIsA ? 1 : -1;
  const nx = _bbAxis[0] * sgn, ny = _bbAxis[1] * sgn, nz = _bbAxis[2] * sgn;
  let incIdx = 0, incDot = Infinity, incSign = 1;
  for (let k = 0; k < 3; k++) {
    const d = incAx[k * 3] * nx + incAx[k * 3 + 1] * ny + incAx[k * 3 + 2] * nz;
    const s = d > 0 ? -1 : 1;
    const v2 = d * s;
    if (v2 < incDot) {
      incDot = v2;
      incIdx = k;
      incSign = s;
    }
  }
  const u = (incIdx + 1) % 3, v = (incIdx + 2) % 3;
  const fx = incCx + incAx[incIdx * 3] * incSign * incH[incIdx];
  const fy = incCy + incAx[incIdx * 3 + 1] * incSign * incH[incIdx];
  const fz = incCz + incAx[incIdx * 3 + 2] * incSign * incH[incIdx];
  let n0 = 0;
  for (let iu = 0; iu < 2; iu++) {
    const su = iu === 0 ? 1 : -1;
    for (let iv = 0; iv < 2; iv++) {
      const sv = iv === 0 ? 1 : -1;
      const s2 = su === 1 ? sv : -sv;
      _bbClip[n0 * 3] = fx + incAx[u * 3] * incH[u] * su + incAx[v * 3] * incH[v] * s2;
      _bbClip[n0 * 3 + 1] = fy + incAx[u * 3 + 1] * incH[u] * su + incAx[v * 3 + 1] * incH[v] * s2;
      _bbClip[n0 * 3 + 2] = fz + incAx[u * 3 + 2] * incH[u] * su + incAx[v * 3 + 2] * incH[v] * s2;
      n0++;
    }
  }
  const ru = (refAxisIdx + 1) % 3, rv = (refAxisIdx + 2) % 3;
  let src = _bbClip, dst = _bbClip2, cnt = n0;
  for (let plane = 0; plane < 4; plane++) {
    const ax = plane < 2 ? ru : rv;
    const sgn2 = plane % 2 === 0 ? 1 : -1;
    const tx = refAx[ax * 3] * sgn2, ty = refAx[ax * 3 + 1] * sgn2, tz = refAx[ax * 3 + 2] * sgn2;
    const offset = refCx * tx + refCy * ty + refCz * tz + refH[ax];
    cnt = clipPolyByPlane(src, cnt, tx, ty, tz, offset, dst);
    const t = src;
    src = dst;
    dst = t;
    if (cnt === 0)
      return;
  }
  const planeD = (refCx + nx * refH[refAxisIdx]) * nx + (refCy + ny * refH[refAxisIdx]) * ny + (refCz + nz * refH[refAxisIdx]) * nz;
  let kept = 0;
  for (let i = 0; i < cnt; i++) {
    const sep = src[i * 3] * nx + src[i * 3 + 1] * ny + src[i * 3 + 2] * nz - planeD;
    if (sep > CONTACT_MARGIN)
      continue;
    src[kept * 3] = src[i * 3];
    src[kept * 3 + 1] = src[i * 3 + 1];
    src[kept * 3 + 2] = src[i * 3 + 2];
    _bbDepth[kept] = -sep;
    kept++;
  }
  if (kept === 0)
    return;
  if (kept > 4) {
    for (let i = 1; i < kept; i++) {
      const d = _bbDepth[i];
      const px = src[i * 3], py = src[i * 3 + 1], pz = src[i * 3 + 2];
      let j = i - 1;
      while (j >= 0 && _bbDepth[j] < d) {
        _bbDepth[j + 1] = _bbDepth[j];
        src[(j + 1) * 3] = src[j * 3];
        src[(j + 1) * 3 + 1] = src[j * 3 + 1];
        src[(j + 1) * 3 + 2] = src[j * 3 + 2];
        j--;
      }
      _bbDepth[j + 1] = d;
      src[(j + 1) * 3] = px;
      src[(j + 1) * 3 + 1] = py;
      src[(j + 1) * 3 + 2] = pz;
    }
    kept = 4;
  }
  for (let i = 0; i < kept; i++) {
    emitBoxContact(store, a, b, src[i * 3], src[i * 3 + 1], src[i * 3 + 2], _bbDepth[i], pool);
  }
}
function emitBoxEdgeContact(store, a, b, depth, i, j, hAx, hAy, hAz, hBx, hBy, hBz, cx, cy, cz, pool) {
  const hA = _bbHA, hB = _bbHB;
  hA[0] = hAx;
  hA[1] = hAy;
  hA[2] = hAz;
  hB[0] = hBx;
  hB[1] = hBy;
  hB[2] = hBz;
  const nx = _bbAxis[0], ny = _bbAxis[1], nz = _bbAxis[2];
  const pA = _bbPA;
  pA[0] = 0;
  pA[1] = 0;
  pA[2] = 0;
  for (let k = 0; k < 3; k++) {
    if (k === i)
      continue;
    const d = k === 0 ? nx : k === 1 ? ny : nz;
    pA[k] = hA[k] * (d >= 0 ? 1 : -1);
  }
  const dAx = i === 0 ? 1 : 0, dAy = i === 1 ? 1 : 0, dAz = i === 2 ? 1 : 0;
  let pBx = cx, pBy = cy, pBz = cz;
  for (let k = 0; k < 3; k++) {
    if (k === j)
      continue;
    const ax = _bbBax[k * 3], ay = _bbBax[k * 3 + 1], az = _bbBax[k * 3 + 2];
    const s = ax * nx + ay * ny + az * nz >= 0 ? -1 : 1;
    pBx += ax * hB[k] * s;
    pBy += ay * hB[k] * s;
    pBz += az * hB[k] * s;
  }
  const dBx = _bbBax[j * 3], dBy = _bbBax[j * 3 + 1], dBz = _bbBax[j * 3 + 2];
  closestPointsTwoSegments(pA[0] - dAx * hA[i], pA[1] - dAy * hA[i], pA[2] - dAz * hA[i], pA[0] + dAx * hA[i], pA[1] + dAy * hA[i], pA[2] + dAz * hA[i], pBx - dBx * hB[j], pBy - dBy * hB[j], pBz - dBz * hB[j], pBx + dBx * hB[j], pBy + dBy * hB[j], pBz + dBz * hB[j], _cpA, _cpB);
  emitBoxContact(store, a, b, (_cpA[0] + _cpB[0]) * 0.5, (_cpA[1] + _cpB[1]) * 0.5, (_cpA[2] + _cpB[2]) * 0.5, depth, pool);
}
function generateContacts(store, a, b, pool) {
  const sA = store.shape[a];
  const sB = store.shape[b];
  if (sA === RigidbodyShape.Sphere && sB === RigidbodyShape.Sphere) {
    detectSphereSphere(store, a, b, pool);
    return;
  }
  if (sA === RigidbodyShape.Sphere && sB === RigidbodyShape.Capsule) {
    detectSphereCapsule(store, a, b, pool);
    return;
  }
  if (sA === RigidbodyShape.Capsule && sB === RigidbodyShape.Sphere) {
    const before = pool.count;
    detectSphereCapsule(store, b, a, pool);
    flipNormalsFrom(pool, before);
    return;
  }
  if (sA === RigidbodyShape.Capsule && sB === RigidbodyShape.Capsule) {
    detectCapsuleCapsule(store, a, b, pool);
    return;
  }
  if (sA === RigidbodyShape.Sphere && sB === RigidbodyShape.Box) {
    detectSphereBox(store, a, b, pool);
    return;
  }
  if (sA === RigidbodyShape.Box && sB === RigidbodyShape.Sphere) {
    const before = pool.count;
    detectSphereBox(store, b, a, pool);
    flipNormalsFrom(pool, before);
    return;
  }
  if (sA === RigidbodyShape.Capsule && sB === RigidbodyShape.Box) {
    detectCapsuleBox(store, a, b, pool);
    return;
  }
  if (sA === RigidbodyShape.Box && sB === RigidbodyShape.Capsule) {
    const before = pool.count;
    detectCapsuleBox(store, b, a, pool);
    flipNormalsFrom(pool, before);
    return;
  }
  if (sA === RigidbodyShape.Box && sB === RigidbodyShape.Box) {
    detectBoxBox(store, a, b, pool);
  }
}
function flipNormalsFrom(pool, from) {
  for (let i = from; i < pool.count; i++)
    flipOneNormal(pool.get(i));
}
function flipOneNormal(c) {
  const ta = c.bodyA;
  c.bodyA = c.bodyB;
  c.bodyB = ta;
  const trAx = c.rAx, trAy = c.rAy, trAz = c.rAz;
  c.rAx = c.rBx;
  c.rAy = c.rBy;
  c.rAz = c.rBz;
  c.rBx = trAx;
  c.rBy = trAy;
  c.rBz = trAz;
  c.nx = -c.nx;
  c.ny = -c.ny;
  c.nz = -c.nz;
}
function findContacts(store, pool) {
  store.updateAabbs();
  const pairs = store.getCollisionPairs();
  for (let p = 0; p < pairs.length; p += 2) {
    const i = pairs[p];
    const j = pairs[p + 1];
    if (!aabbOverlap(store, i, j))
      continue;
    generateContacts(store, i, j, pool);
  }
  const g = store.groundIndex;
  if (g >= 0) {
    const minA = store.aabbMin;
    for (let i = 0; i < store.count; i++) {
      if (store.invMass[i] <= 0)
        continue;
      if (minA[i * 3 + 1] > CONTACT_MARGIN)
        continue;
      detectFloor(store, i, g, pool);
    }
  }
}
function detectFloor(store, a, g, pool) {
  const ai = a * 3;
  const pos = store.positions;
  const gx = pos[g * 3 + 0];
  const gy = pos[g * 3 + 1];
  const gz = pos[g * 3 + 2];
  const emit = (px, py, pz, depth) => {
    const c = pool.acquire();
    c.bodyA = a;
    c.bodyB = g;
    c.nx = 0;
    c.ny = -1;
    c.nz = 0;
    c.depth = depth;
    c.rAx = px - pos[ai + 0];
    c.rAy = py - pos[ai + 1];
    c.rAz = pz - pos[ai + 2];
    c.rBx = px - gx;
    c.rBy = py - gy;
    c.rBz = pz - gz;
    combineMaterials(store, a, g, c);
  };
  const cx = pos[ai + 0];
  const cy = pos[ai + 1];
  const cz = pos[ai + 2];
  switch (store.shape[a]) {
    case RigidbodyShape.Sphere: {
      const r = store.size[ai + 0];
      const low = cy - r;
      if (low <= CONTACT_MARGIN)
        emit(cx, low, cz, -low);
      break;
    }
    case RigidbodyShape.Capsule: {
      const r = store.size[ai + 0];
      const h = store.size[ai + 1] * 0.5;
      const ax = _capPoint;
      capsuleAxis(store, a, ax);
      for (const sgn of [-1, 1]) {
        const ex = cx + ax[0] * h * sgn;
        const ey = cy + ax[1] * h * sgn;
        const ez = cz + ax[2] * h * sgn;
        const low = ey - r;
        if (low <= CONTACT_MARGIN)
          emit(ex, low, ez, -low);
      }
      break;
    }
    case RigidbodyShape.Box: {
      const hx = store.size[ai + 0];
      const hy = store.size[ai + 1];
      const hz = store.size[ai + 2];
      const out = _capPointB;
      for (let k = 0; k < 8; k++) {
        const lx = k & 1 ? hx : -hx;
        const ly = k & 2 ? hy : -hy;
        const lz = k & 4 ? hz : -hz;
        bodyLocalToWorldDir(store, a, lx, ly, lz, out);
        const wy = cy + out[1];
        if (wy <= CONTACT_MARGIN)
          emit(cx + out[0], wy, cz + out[2], -wy);
      }
      break;
    }
  }
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/world.js
var World = class {
  constructor(gravity) {
    this.solverIterations = 10;
    this.manifolds = new ManifoldCache();
    this.dampCacheDt = -1;
    this.linDampFactor = null;
    this.angDampFactor = null;
    this.windX = 0;
    this.windY = 0;
    this.windZ = 0;
    this.windTurbulence = 0;
    this.windFrequency = 0.35;
    this.windClock = 0;
    this.gravity = new Vec3(gravity.x, gravity.y, gravity.z);
  }
  setGravity(g) {
    this.gravity.x = g.x;
    this.gravity.y = g.y;
    this.gravity.z = g.z;
  }
  setWind(wind) {
    this.windTurbulence = Math.min(1, Math.max(0, wind?.turbulence ?? 0));
    this.windFrequency = Math.max(0, wind?.frequency ?? 0.35);
    const d = wind?.direction;
    const len = d ? Math.hypot(d.x, d.y, d.z) : 0;
    if (!wind || !d || len < 1e-9 || wind.strength === 0) {
      this.windX = this.windY = this.windZ = 0;
      return;
    }
    const s = wind.strength / len;
    this.windX = d.x * s;
    this.windY = d.y * s;
    this.windZ = d.z * s;
  }
  getWind() {
    const strength = Math.hypot(this.windX, this.windY, this.windZ);
    if (strength === 0)
      return null;
    return {
      direction: new Vec3(this.windX / strength, this.windY / strength, this.windZ / strength),
      strength,
      turbulence: this.windTurbulence,
      frequency: this.windFrequency
    };
  }
  step(store, constraints, cache, contacts, dt) {
    if (dt <= 0)
      return;
    const N = store.count;
    const types = store.type;
    const lv = store.linearVelocities;
    const av = store.angularVelocities;
    const pos = store.positions;
    const ori = store.orientations;
    const ldamp = store.linearDamping;
    const adamp = store.angularDamping;
    const invMass = store.invMass;
    let gx = this.gravity.x;
    let gy = this.gravity.y;
    let gz = this.gravity.z;
    if (this.windX !== 0 || this.windY !== 0 || this.windZ !== 0) {
      this.windClock += dt;
      let gust = 1;
      if (this.windTurbulence > 0 && this.windFrequency > 0) {
        const t = this.windClock * this.windFrequency * Math.PI * 2;
        gust = 1 + this.windTurbulence * 0.5 * (Math.sin(t) + Math.sin(t * 0.37 + 1.3));
      }
      gx += this.windX * gust;
      gy += this.windY * gust;
      gz += this.windZ * gust;
    }
    if (this.dampCacheDt !== dt || !this.linDampFactor || this.linDampFactor.length !== N) {
      this.dampCacheDt = dt;
      this.linDampFactor = new Float32Array(N);
      this.angDampFactor = new Float32Array(N);
      for (let i = 0; i < N; i++) {
        this.linDampFactor[i] = Math.pow(Math.max(0, 1 - ldamp[i]), dt);
        this.angDampFactor[i] = Math.pow(Math.max(0, 1 - adamp[i]), dt);
      }
    }
    const linDamp = this.linDampFactor;
    const angDamp = this.angDampFactor;
    for (let i = 0; i < N; i++) {
      if (types[i] !== RigidbodyType.Dynamic || invMass[i] <= 0)
        continue;
      const i3 = i * 3;
      lv[i3 + 0] += gx * dt;
      lv[i3 + 1] += gy * dt;
      lv[i3 + 2] += gz * dt;
      const ld = linDamp[i];
      const ad = angDamp[i];
      lv[i3 + 0] *= ld;
      lv[i3 + 1] *= ld;
      lv[i3 + 2] *= ld;
      av[i3 + 0] *= ad;
      av[i3 + 1] *= ad;
      av[i3 + 2] *= ad;
    }
    contacts.reset();
    findContacts(store, contacts);
    if (constraints.length > 0 || contacts.count > 0) {
      solveConstraints(store, constraints, cache, contacts, dt, this.solverIterations, this.manifolds);
      applySplitImpulsePush(store, dt);
      saveContactImpulses(store, contacts, this.manifolds);
    } else {
      this.manifolds.clear();
    }
    const MAX_ANGVEL_DT = Math.PI * 0.5;
    const MAX_LINVEL_DT = 5;
    for (let i = 0; i < N; i++) {
      if (types[i] !== RigidbodyType.Dynamic || invMass[i] <= 0)
        continue;
      const i3 = i * 3;
      const i4 = i * 4;
      const vx = lv[i3 + 0], vy = lv[i3 + 1], vz = lv[i3 + 2];
      const vmag = Math.sqrt(vx * vx + vy * vy + vz * vz);
      if (vmag * dt > MAX_LINVEL_DT) {
        const scale = MAX_LINVEL_DT / (vmag * dt);
        lv[i3 + 0] = vx * scale;
        lv[i3 + 1] = vy * scale;
        lv[i3 + 2] = vz * scale;
      }
      pos[i3 + 0] += lv[i3 + 0] * dt;
      pos[i3 + 1] += lv[i3 + 1] * dt;
      pos[i3 + 2] += lv[i3 + 2] * dt;
      let wx = av[i3 + 0];
      let wy = av[i3 + 1];
      let wz = av[i3 + 2];
      const wmag = Math.sqrt(wx * wx + wy * wy + wz * wz);
      if (wmag * dt > MAX_ANGVEL_DT) {
        const scale = MAX_ANGVEL_DT / (wmag * dt);
        wx *= scale;
        wy *= scale;
        wz *= scale;
        av[i3 + 0] = wx;
        av[i3 + 1] = wy;
        av[i3 + 2] = wz;
      }
      if (wx !== 0 || wy !== 0 || wz !== 0) {
        const qx = ori[i4 + 0];
        const qy = ori[i4 + 1];
        const qz = ori[i4 + 2];
        const qw = ori[i4 + 3];
        const dx = qw * wx + wy * qz - wz * qy;
        const dy = qw * wy + wz * qx - wx * qz;
        const dz = qw * wz + wx * qy - wy * qx;
        const dw = -(wx * qx + wy * qy + wz * qz);
        const half = 0.5 * dt;
        const nx = qx + dx * half;
        const ny = qy + dy * half;
        const nz = qz + dz * half;
        const nw = qw + dw * half;
        const len2 = nx * nx + ny * ny + nz * nz + nw * nw;
        if (len2 > 0) {
          const inv = 1 / Math.sqrt(len2);
          ori[i4 + 0] = nx * inv;
          ori[i4 + 1] = ny * inv;
          ori[i4 + 2] = nz * inv;
          ori[i4 + 3] = nw * inv;
        }
      }
    }
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/physics/physics.js
var _bodyMat = new Float32Array(16);
var _boneMat = new Float32Array(16);
var _scratchQuat = new Quat(0, 0, 0, 1);
var RezePhysics = class {
  constructor(rigidbodies, joints = []) {
    this.firstFrame = true;
    this.timeAccum = 0;
    this.fixedTimeStep = 1 / 60;
    this.maxSubSteps = 6;
    this.stepCostEmaMs = 0.5;
    this.stepBudgetMs = 8;
    this.teleportCount = 0;
    this.rigidbodies = rigidbodies;
    this.joints = joints;
    const ground = {
      name: "__ground__",
      englishName: "__ground__",
      boneIndex: -1,
      group: 0,
      collisionMask: 65535,
      shape: RigidbodyShape.Box,
      size: new Vec3(500, 1, 500),
      shapePosition: new Vec3(0, -1, 0),
      shapeRotation: new Vec3(0, 0, 0),
      mass: 0,
      linearDamping: 0,
      angularDamping: 0,
      restitution: 0,
      friction: 0.6,
      type: RigidbodyType.Static,
      bodyOffsetMatrixInverse: Mat4.identity()
    };
    this.store = new RigidBodyStore([...rigidbodies, ground]);
    const gi = this.store.count - 1;
    this.store.collisionGroup[gi] = 0;
    this.store.willCollideMask[gi] = 0;
    this.store.groundIndex = gi;
    this.world = new World(new Vec3(0, -98, 0));
    this.constraints = buildConstraints(rigidbodies, joints);
    this.solverCache = new SolverCache(this.constraints);
    this.contacts = new ContactPool();
    this.prevPositions = new Float32Array(this.store.count * 3);
    this.prevOrientations = new Float32Array(this.store.count * 4);
    this.kinTargetPos = new Float32Array(this.store.count * 3);
    this.kinTargetOri = new Float32Array(this.store.count * 4);
    this.kinTargetVel = new Float32Array(this.store.count * 3);
    this.kinTargetAngVel = new Float32Array(this.store.count * 3);
    this.kinRoot = this.buildKinematicRoots();
    this.teleportFlags = new Uint8Array(this.store.count);
    this.alignPinned = new Uint8Array(this.store.count);
    const types = this.store.type;
    for (const c of this.constraints) {
      const tA = types[c.bodyA];
      const tB = types[c.bodyB];
      const aFollows = tA === RigidbodyType.Static || tA === RigidbodyType.Kinematic;
      const bFollows = tB === RigidbodyType.Static || tB === RigidbodyType.Kinematic;
      if (aFollows && this.store.aligned[c.bodyB])
        this.alignPinned[c.bodyB] = 1;
      if (bFollows && this.store.aligned[c.bodyA])
        this.alignPinned[c.bodyA] = 1;
    }
  }
  // BFS over the joint graph from every kinematic body, assigning each
  // reachable dynamic body the kinematic body it (transitively) hangs off.
  buildKinematicRoots() {
    const N = this.store.count;
    const root = new Int32Array(N).fill(-1);
    const types = this.store.type;
    const adj = Array.from({ length: N }, () => []);
    for (const c of this.constraints) {
      adj[c.bodyA].push(c.bodyB);
      adj[c.bodyB].push(c.bodyA);
    }
    const queue = [];
    for (let i = 0; i < N; i++) {
      if (types[i] === RigidbodyType.Static || types[i] === RigidbodyType.Kinematic) {
        root[i] = i;
        queue.push(i);
      }
    }
    for (let h = 0; h < queue.length; h++) {
      const i = queue[h];
      for (const j of adj[i]) {
        if (root[j] !== -1)
          continue;
        root[j] = root[i];
        queue.push(j);
      }
    }
    return root;
  }
  // Snapshot the current body pose as the interpolation "previous" state.
  savePrevState() {
    this.prevPositions.set(this.store.positions);
    this.prevOrientations.set(this.store.orientations);
  }
  setGravity(gravity) {
    this.world.setGravity(gravity);
  }
  getGravity() {
    return this.world.gravity;
  }
  /** World-wide air movement. See {@link WindOptions}; null is still air. */
  setWind(wind) {
    this.world.setWind(wind);
  }
  getWind() {
    return this.world.getWind();
  }
  getRigidbodies() {
    return this.rigidbodies;
  }
  getJoints() {
    return this.joints;
  }
  getStore() {
    return this.store;
  }
  getRigidbodyTransforms() {
    const out = [];
    const pos = this.store.positions;
    const ori = this.store.orientations;
    for (let i = 0; i < this.store.count; i++) {
      const i3 = i * 3;
      const i4 = i * 4;
      out.push({
        position: new Vec3(pos[i3 + 0], pos[i3 + 1], pos[i3 + 2]),
        rotation: new Quat(ori[i4 + 0], ori[i4 + 1], ori[i4 + 2], ori[i4 + 3])
      });
    }
    return out;
  }
  // Snap dynamic bodies back to their bone-driven pose, zero velocities.
  // Used when the simulation diverged or the user scrubbed the timeline.
  reset(boneWorldMatrices) {
    if (this.firstFrame)
      return;
    this.snapBodiesToBones(boneWorldMatrices);
    this.savePrevState();
    this.kinTargetPos.set(this.store.positions);
    this.kinTargetOri.set(this.store.orientations);
    this.kinTargetVel.fill(0);
    this.kinTargetAngVel.fill(0);
    this.timeAccum = 0;
  }
  step(dt, boneWorldMatrices, boneInverseBindMatrices) {
    if (this.firstFrame) {
      this.store.computeBoneOffsets(boneInverseBindMatrices);
      this.snapBodiesToBones(boneWorldMatrices);
      this.savePrevState();
      this.kinTargetPos.set(this.store.positions);
      this.kinTargetOri.set(this.store.orientations);
      this.firstFrame = false;
    }
    if (this.computeKinematicTargets(boneWorldMatrices, dt)) {
      this.teleportCount++;
      this.carryDynamicThroughTeleport();
      this.snapKinematicToTargets(true);
      this.savePrevState();
    }
    this.timeAccum += dt;
    let nSub = Math.floor(this.timeAccum / this.fixedTimeStep);
    if (nSub > this.maxSubSteps)
      nSub = this.maxSubSteps;
    const affordable = Math.max(1, Math.floor(this.stepBudgetMs / Math.max(0.05, this.stepCostEmaMs)));
    if (nSub > affordable)
      nSub = affordable;
    for (let k = 0; k < nSub; k++) {
      this.savePrevState();
      this.advanceKinematicToTargets(1 / (nSub - k));
      const tStep = performance.now();
      this.world.step(this.store, this.constraints, this.solverCache, this.contacts, this.fixedTimeStep);
      this.stepCostEmaMs += (performance.now() - tStep - this.stepCostEmaMs) * 0.2;
      this.restoreNonFiniteBodies();
      this.timeAccum -= this.fixedTimeStep;
    }
    if (this.timeAccum >= this.fixedTimeStep) {
      this.timeAccum = 0;
      this.snapKinematicToTargets(false, true);
    }
    this.alignPinnedBodiesToBones(boneWorldMatrices);
    const alpha = this.fixedTimeStep > 0 ? this.timeAccum / this.fixedTimeStep : 0;
    this.applyDynamicsToBones(boneWorldMatrices, alpha);
  }
  // Snap all bone-bound bodies to boneWorld × bodyOffset, zero velocities.
  snapBodiesToBones(boneWorldMatrices) {
    const N = this.store.count;
    const offsets = this.store.bodyOffsetMatrix;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const lv = this.store.linearVelocities;
    const av = this.store.angularVelocities;
    const boneIdx = this.store.boneIndex;
    for (let i = 0; i < N; i++) {
      const b = boneIdx[i];
      if (b < 0 || b >= boneWorldMatrices.length)
        continue;
      Mat4.multiplyArrays(boneWorldMatrices[b].values, 0, offsets, i * 16, _bodyMat, 0);
      const i3 = i * 3;
      const i4 = i * 4;
      positions[i3 + 0] = _bodyMat[12];
      positions[i3 + 1] = _bodyMat[13];
      positions[i3 + 2] = _bodyMat[14];
      Mat4.toQuatFromArrayInto(_bodyMat, 0, _scratchQuat);
      orientations[i4 + 0] = _scratchQuat.x;
      orientations[i4 + 1] = _scratchQuat.y;
      orientations[i4 + 2] = _scratchQuat.z;
      orientations[i4 + 3] = _scratchQuat.w;
      lv[i3 + 0] = 0;
      lv[i3 + 1] = 0;
      lv[i3 + 2] = 0;
      av[i3 + 0] = 0;
      av[i3 + 1] = 0;
      av[i3 + 2] = 0;
    }
  }
  // Fill kinTargetPos/kinTargetOri = boneWorld × bodyOffset for every bone-
  // bound Static/Kinematic body. Returns true if any target is discontinuous
  // with the current body pose — farther than continuous motion can carry it
  // in one render frame, or rotated more than 90°.
  computeKinematicTargets(boneWorldMatrices, dt) {
    const N = this.store.count;
    const offsets = this.store.bodyOffsetMatrix;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const types = this.store.type;
    const boneIdx = this.store.boneIndex;
    const tp = this.kinTargetPos;
    const to = this.kinTargetOri;
    const maxJump = Math.max(4, 250 * dt);
    const maxJumpSq = maxJump * maxJump;
    const flags = this.teleportFlags;
    let teleport = false;
    const tv = this.kinTargetVel;
    const tav = this.kinTargetAngVel;
    const invDt = dt > 0 ? 1 / dt : 0;
    for (let i = 0; i < N; i++) {
      flags[i] = 0;
      const t = types[i];
      if (t !== RigidbodyType.Static && t !== RigidbodyType.Kinematic)
        continue;
      const b = boneIdx[i];
      if (b < 0 || b >= boneWorldMatrices.length)
        continue;
      Mat4.multiplyArrays(boneWorldMatrices[b].values, 0, offsets, i * 16, _bodyMat, 0);
      const i3 = i * 3;
      const i4 = i * 4;
      const oldTx = tp[i3 + 0], oldTy = tp[i3 + 1], oldTz = tp[i3 + 2];
      const oldOx = to[i4 + 0], oldOy = to[i4 + 1], oldOz = to[i4 + 2], oldOw = to[i4 + 3];
      tp[i3 + 0] = _bodyMat[12];
      tp[i3 + 1] = _bodyMat[13];
      tp[i3 + 2] = _bodyMat[14];
      Mat4.toQuatFromArrayInto(_bodyMat, 0, _scratchQuat);
      const nOx = _scratchQuat.x, nOy = _scratchQuat.y, nOz = _scratchQuat.z, nOw = _scratchQuat.w;
      to[i4 + 0] = nOx;
      to[i4 + 1] = nOy;
      to[i4 + 2] = nOz;
      to[i4 + 3] = nOw;
      const dx = tp[i3 + 0] - positions[i3 + 0];
      const dy = tp[i3 + 1] - positions[i3 + 1];
      const dz = tp[i3 + 2] - positions[i3 + 2];
      const dot = to[i4 + 0] * orientations[i4 + 0] + to[i4 + 1] * orientations[i4 + 1] + to[i4 + 2] * orientations[i4 + 2] + to[i4 + 3] * orientations[i4 + 3];
      if (dx * dx + dy * dy + dz * dz > maxJumpSq || Math.abs(dot) < 0.7071) {
        flags[i] = 1;
        teleport = true;
        tv[i3 + 0] = 0;
        tv[i3 + 1] = 0;
        tv[i3 + 2] = 0;
        tav[i3 + 0] = 0;
        tav[i3 + 1] = 0;
        tav[i3 + 2] = 0;
        continue;
      }
      tv[i3 + 0] = (tp[i3 + 0] - oldTx) * invDt;
      tv[i3 + 1] = (tp[i3 + 1] - oldTy) * invDt;
      tv[i3 + 2] = (tp[i3 + 2] - oldTz) * invDt;
      const cox = -oldOx, coy = -oldOy, coz = -oldOz, cow = oldOw;
      const qdx = nOw * cox + nOx * cow + nOy * coz - nOz * coy;
      const qdy = nOw * coy - nOx * coz + nOy * cow + nOz * cox;
      const qdz = nOw * coz + nOx * coy - nOy * cox + nOz * cow;
      const qdw = nOw * cow - nOx * cox - nOy * coy - nOz * coz;
      const sign = qdw < 0 ? -1 : 1;
      tav[i3 + 0] = 2 * sign * qdx * invDt;
      tav[i3 + 1] = 2 * sign * qdy * invDt;
      tav[i3 + 2] = 2 * sign * qdz * invDt;
    }
    return teleport;
  }
  // Move kinematic bodies fraction f of the way to the frame target with the
  // target-trajectory velocity, so joints see continuous anchor motion (and a
  // smooth velocity signal) instead of a frame-sized jump on substep 1.
  advanceKinematicToTargets(f) {
    const N = this.store.count;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const lv = this.store.linearVelocities;
    const av = this.store.angularVelocities;
    const types = this.store.type;
    const boneIdx = this.store.boneIndex;
    const tp = this.kinTargetPos;
    const to = this.kinTargetOri;
    const tv = this.kinTargetVel;
    const tav = this.kinTargetAngVel;
    for (let i = 0; i < N; i++) {
      const t = types[i];
      if (t !== RigidbodyType.Static && t !== RigidbodyType.Kinematic)
        continue;
      const b = boneIdx[i];
      if (b < 0)
        continue;
      const i3 = i * 3;
      const i4 = i * 4;
      positions[i3 + 0] += (tp[i3 + 0] - positions[i3 + 0]) * f;
      positions[i3 + 1] += (tp[i3 + 1] - positions[i3 + 1]) * f;
      positions[i3 + 2] += (tp[i3 + 2] - positions[i3 + 2]) * f;
      lv[i3 + 0] = tv[i3 + 0];
      lv[i3 + 1] = tv[i3 + 1];
      lv[i3 + 2] = tv[i3 + 2];
      av[i3 + 0] = tav[i3 + 0];
      av[i3 + 1] = tav[i3 + 1];
      av[i3 + 2] = tav[i3 + 2];
      const oldOx = orientations[i4 + 0], oldOy = orientations[i4 + 1];
      const oldOz = orientations[i4 + 2], oldOw = orientations[i4 + 3];
      let tx = to[i4 + 0], ty = to[i4 + 1], tz = to[i4 + 2], tw = to[i4 + 3];
      if (oldOx * tx + oldOy * ty + oldOz * tz + oldOw * tw < 0) {
        tx = -tx;
        ty = -ty;
        tz = -tz;
        tw = -tw;
      }
      let newOx = oldOx + (tx - oldOx) * f;
      let newOy = oldOy + (ty - oldOy) * f;
      let newOz = oldOz + (tz - oldOz) * f;
      let newOw = oldOw + (tw - oldOw) * f;
      const len2 = newOx * newOx + newOy * newOy + newOz * newOz + newOw * newOw;
      if (len2 > 1e-12) {
        const inv = 1 / Math.sqrt(len2);
        newOx *= inv;
        newOy *= inv;
        newOz *= inv;
        newOw *= inv;
      } else {
        newOx = tx;
        newOy = ty;
        newOz = tz;
        newOw = tw;
      }
      orientations[i4 + 0] = newOx;
      orientations[i4 + 1] = newOy;
      orientations[i4 + 2] = newOz;
      orientations[i4 + 3] = newOw;
    }
  }
  // Snap kinematic bodies straight to the frame target with zero velocity.
  // Used on teleports (onlyFlagged) and when the substep budget runs out
  // mid-catchup (all).
  /**
   * Put kinematic bodies exactly on their targets.
   *
   * `keepTrajectoryVelocity` decides what the cloth is then told about how
   * those bodies got there, and the two callers want opposite answers.
   *
   * After a teleport the honest answer is "nothing" — a scrub is not motion
   * and handing the solver the implied velocity is what used to fling cloth
   * across the discontinuity.
   *
   * After the substep budget is exhausted it is the opposite. The body really
   * did travel along its animated trajectory this frame; the simulation just
   * could not afford to walk it there in steps. Zeroing there tells every
   * dynamic body in contact that the character stopped dead, so cloth loses
   * its drag and is teleported by the body instead of dragged by it — it stops
   * flowing and starts juddering. That branch only fires on a device already
   * running under its refresh rate, which is precisely where the simulation
   * can least afford to also look broken. The trajectory velocity is already
   * computed every frame in kinTargetVel; it just needs to survive.
   */
  snapKinematicToTargets(onlyFlagged, keepTrajectoryVelocity = false) {
    const N = this.store.count;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const lv = this.store.linearVelocities;
    const av = this.store.angularVelocities;
    const types = this.store.type;
    const boneIdx = this.store.boneIndex;
    const tp = this.kinTargetPos;
    const to = this.kinTargetOri;
    const tv = this.kinTargetVel;
    const tav = this.kinTargetAngVel;
    const flags = this.teleportFlags;
    for (let i = 0; i < N; i++) {
      const t = types[i];
      if (t !== RigidbodyType.Static && t !== RigidbodyType.Kinematic)
        continue;
      if (boneIdx[i] < 0)
        continue;
      if (onlyFlagged && !flags[i])
        continue;
      const i3 = i * 3;
      const i4 = i * 4;
      positions[i3 + 0] = tp[i3 + 0];
      positions[i3 + 1] = tp[i3 + 1];
      positions[i3 + 2] = tp[i3 + 2];
      orientations[i4 + 0] = to[i4 + 0];
      orientations[i4 + 1] = to[i4 + 1];
      orientations[i4 + 2] = to[i4 + 2];
      orientations[i4 + 3] = to[i4 + 3];
      if (keepTrajectoryVelocity) {
        lv[i3 + 0] = tv[i3 + 0];
        lv[i3 + 1] = tv[i3 + 1];
        lv[i3 + 2] = tv[i3 + 2];
        av[i3 + 0] = tav[i3 + 0];
        av[i3 + 1] = tav[i3 + 1];
        av[i3 + 2] = tav[i3 + 2];
      } else {
        lv[i3 + 0] = 0;
        lv[i3 + 1] = 0;
        lv[i3 + 2] = 0;
        av[i3 + 0] = 0;
        av[i3 + 1] = 0;
        av[i3 + 2] = 0;
      }
    }
  }
  // Rigidly carry each dynamic body whose kinematic root teleported along
  // with that root's current→target transform delta (velocity zeroed),
  // preserving the cloth pose relative to the character across the jump.
  // Must run before snapKinematicToTargets (it reads the pre-snap pose).
  carryDynamicThroughTeleport() {
    const N = this.store.count;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const lv = this.store.linearVelocities;
    const av = this.store.angularVelocities;
    const types = this.store.type;
    const tp = this.kinTargetPos;
    const to = this.kinTargetOri;
    const root = this.kinRoot;
    const flags = this.teleportFlags;
    for (let i = 0; i < N; i++) {
      if (types[i] !== RigidbodyType.Dynamic)
        continue;
      const k = root[i];
      if (k < 0 || !flags[k] || this.store.boneIndex[k] < 0)
        continue;
      const k3 = k * 3;
      const k4 = k * 4;
      const cx = -orientations[k4 + 0], cy = -orientations[k4 + 1], cz = -orientations[k4 + 2], cw = orientations[k4 + 3];
      const txq = to[k4 + 0], tyq = to[k4 + 1], tzq = to[k4 + 2], twq = to[k4 + 3];
      const rx = twq * cx + txq * cw + tyq * cz - tzq * cy;
      const ry = twq * cy - txq * cz + tyq * cw + tzq * cx;
      const rz = twq * cz + txq * cy - tyq * cx + tzq * cw;
      const rw = twq * cw - txq * cx - tyq * cy - tzq * cz;
      const i3 = i * 3;
      const i4 = i * 4;
      const ox = positions[i3 + 0] - positions[k3 + 0];
      const oy = positions[i3 + 1] - positions[k3 + 1];
      const oz = positions[i3 + 2] - positions[k3 + 2];
      const c1x = ry * oz - rz * oy;
      const c1y = rz * ox - rx * oz;
      const c1z = rx * oy - ry * ox;
      const c2x = ry * c1z - rz * c1y;
      const c2y = rz * c1x - rx * c1z;
      const c2z = rx * c1y - ry * c1x;
      positions[i3 + 0] = tp[k3 + 0] + ox + 2 * (rw * c1x + c2x);
      positions[i3 + 1] = tp[k3 + 1] + oy + 2 * (rw * c1y + c2y);
      positions[i3 + 2] = tp[k3 + 2] + oz + 2 * (rw * c1z + c2z);
      const qx = orientations[i4 + 0], qy = orientations[i4 + 1], qz = orientations[i4 + 2], qw = orientations[i4 + 3];
      let nx = rw * qx + rx * qw + ry * qz - rz * qy;
      let ny = rw * qy - rx * qz + ry * qw + rz * qx;
      let nz = rw * qz + rx * qy - ry * qx + rz * qw;
      let nw = rw * qw - rx * qx - ry * qy - rz * qz;
      const len2 = nx * nx + ny * ny + nz * nz + nw * nw;
      if (len2 > 1e-12) {
        const inv = 1 / Math.sqrt(len2);
        nx *= inv;
        ny *= inv;
        nz *= inv;
        nw *= inv;
        orientations[i4 + 0] = nx;
        orientations[i4 + 1] = ny;
        orientations[i4 + 2] = nz;
        orientations[i4 + 3] = nw;
      }
      lv[i3 + 0] = 0;
      lv[i3 + 1] = 0;
      lv[i3 + 2] = 0;
      av[i3 + 0] = 0;
      av[i3 + 1] = 0;
      av[i3 + 2] = 0;
    }
  }
  // Overwrite pinned mode-2 bodies' positions with boneWorld × bodyOffset
  // from the animated bone pose, keeping simulated orientation and
  // velocities. prevPositions follows so interpolation doesn't streak.
  alignPinnedBodiesToBones(boneWorldMatrices) {
    const N = this.store.count;
    const pinned = this.alignPinned;
    const boneIdx = this.store.boneIndex;
    const offsets = this.store.bodyOffsetMatrix;
    const positions = this.store.positions;
    const prevPos = this.prevPositions;
    for (let i = 0; i < N; i++) {
      if (!pinned[i])
        continue;
      const b = boneIdx[i];
      if (b < 0 || b >= boneWorldMatrices.length)
        continue;
      Mat4.multiplyArrays(boneWorldMatrices[b].values, 0, offsets, i * 16, _bodyMat, 0);
      const i3 = i * 3;
      positions[i3 + 0] = _bodyMat[12];
      positions[i3 + 1] = _bodyMat[13];
      positions[i3 + 2] = _bodyMat[14];
      prevPos[i3 + 0] = _bodyMat[12];
      prevPos[i3 + 1] = _bodyMat[13];
      prevPos[i3 + 2] = _bodyMat[14];
    }
  }
  // Backstop: if a dynamic body's state went non-finite despite the velocity
  // caps, restore its previous-substep pose with zero velocity instead of
  // letting NaNs spread through constraints and contacts. Runs after every
  // substep so prevState is always a finite pose.
  restoreNonFiniteBodies() {
    const N = this.store.count;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const lv = this.store.linearVelocities;
    const av = this.store.angularVelocities;
    const types = this.store.type;
    const prevPos = this.prevPositions;
    const prevOri = this.prevOrientations;
    for (let i = 0; i < N; i++) {
      if (types[i] !== RigidbodyType.Dynamic)
        continue;
      const i3 = i * 3;
      const i4 = i * 4;
      const s = positions[i3 + 0] + positions[i3 + 1] + positions[i3 + 2] + orientations[i4 + 0] + orientations[i4 + 1] + orientations[i4 + 2] + orientations[i4 + 3] + lv[i3 + 0] + lv[i3 + 1] + lv[i3 + 2] + av[i3 + 0] + av[i3 + 1] + av[i3 + 2];
      if (Number.isFinite(s))
        continue;
      positions[i3 + 0] = prevPos[i3 + 0];
      positions[i3 + 1] = prevPos[i3 + 1];
      positions[i3 + 2] = prevPos[i3 + 2];
      orientations[i4 + 0] = prevOri[i4 + 0];
      orientations[i4 + 1] = prevOri[i4 + 1];
      orientations[i4 + 2] = prevOri[i4 + 2];
      orientations[i4 + 3] = prevOri[i4 + 3];
      lv[i3 + 0] = 0;
      lv[i3 + 1] = 0;
      lv[i3 + 2] = 0;
      av[i3 + 0] = 0;
      av[i3 + 1] = 0;
      av[i3 + 2] = 0;
    }
  }
  // Dynamic bodies write their transform back to the bone matrix:
  //   boneWorld = bodyWorld × bodyOffsetInverse.
  // The body pose is the render-interpolated pose between the previous and current
  // substep states (alpha = fraction into the next step), which removes fixed-step judder.
  applyDynamicsToBones(boneWorldMatrices, alpha) {
    const N = this.store.count;
    const inv = this.store.bodyOffsetInverse;
    const positions = this.store.positions;
    const orientations = this.store.orientations;
    const prevPos = this.prevPositions;
    const prevOri = this.prevOrientations;
    const types = this.store.type;
    const boneIdx = this.store.boneIndex;
    const oneMinus = 1 - alpha;
    for (let i = 0; i < N; i++) {
      if (types[i] !== RigidbodyType.Dynamic)
        continue;
      const b = boneIdx[i];
      if (b < 0 || b >= boneWorldMatrices.length)
        continue;
      const i3 = i * 3;
      const i4 = i * 4;
      const px = prevPos[i3 + 0] * oneMinus + positions[i3 + 0] * alpha;
      const py = prevPos[i3 + 1] * oneMinus + positions[i3 + 1] * alpha;
      const pz = prevPos[i3 + 2] * oneMinus + positions[i3 + 2] * alpha;
      const ax = prevOri[i4 + 0], ay = prevOri[i4 + 1], az = prevOri[i4 + 2], aw = prevOri[i4 + 3];
      let bx = orientations[i4 + 0], by = orientations[i4 + 1], bz = orientations[i4 + 2], bw = orientations[i4 + 3];
      if (ax * bx + ay * by + az * bz + aw * bw < 0) {
        bx = -bx;
        by = -by;
        bz = -bz;
        bw = -bw;
      }
      let qx = ax * oneMinus + bx * alpha;
      let qy = ay * oneMinus + by * alpha;
      let qz = az * oneMinus + bz * alpha;
      let qw = aw * oneMinus + bw * alpha;
      const ql = Math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
      if (ql > 0) {
        const invL = 1 / ql;
        qx *= invL;
        qy *= invL;
        qz *= invL;
        qw *= invL;
      } else {
        qx = 0;
        qy = 0;
        qz = 0;
        qw = 1;
      }
      Mat4.fromPositionRotationInto(px, py, pz, qx, qy, qz, qw, _bodyMat);
      Mat4.multiplyArrays(_bodyMat, 0, inv, i * 16, _boneMat, 0);
      if (Number.isFinite(_boneMat[0]) && Math.abs(_boneMat[0]) < 1e6) {
        const v = boneWorldMatrices[b].values;
        if (this.alignPinned[i]) {
          v[0] = _boneMat[0];
          v[1] = _boneMat[1];
          v[2] = _boneMat[2];
          v[4] = _boneMat[4];
          v[5] = _boneMat[5];
          v[6] = _boneMat[6];
          v[8] = _boneMat[8];
          v[9] = _boneMat[9];
          v[10] = _boneMat[10];
        } else {
          v.set(_boneMat);
        }
      }
    }
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/pmx-loader.js
var PmxLoader = class _PmxLoader {
  constructor(buffer) {
    this.offset = 0;
    this.encoding = 0;
    this.additionalVec4Count = 0;
    this.vertexIndexSize = 0;
    this.textureIndexSize = 0;
    this.materialIndexSize = 0;
    this.boneIndexSize = 0;
    this.morphIndexSize = 0;
    this.rigidBodyIndexSize = 0;
    this.textures = [];
    this.materials = [];
    this.bones = [];
    this.inverseBindMatrices = null;
    this.joints0 = null;
    this.weights0 = null;
    this.morphs = [];
    this.vertexCount = 0;
    this.rigidbodies = [];
    this.joints = [];
    this.warnings = [];
    this.view = new DataView(buffer);
  }
  // Parse problems are non-fatal (the mesh may still render), but they must
  // be queryable afterwards — a rig whose rigidbody section failed to parse
  // silently loses physics, and console.warn alone drowns in browser log
  // limits. Collected warnings ship on the Model (getLoadWarnings()).
  warn(message, error) {
    const full = error instanceof Error ? `${message}: ${error.message}` : message;
    this.warnings.push(full);
    console.warn(message, error ?? "");
  }
  static async load(url) {
    return _PmxLoader.loadFromReader(createFetchAssetReader(), url);
  }
  static loadFromBuffer(buffer) {
    return new _PmxLoader(buffer).parse();
  }
  static async loadFromReader(reader, pmxLogicalPath) {
    const buffer = await reader.readBinary(pmxLogicalPath);
    return _PmxLoader.loadFromBuffer(buffer);
  }
  parse() {
    this.parseHeader();
    const { positions, normals, uvs } = this.parseVertices();
    this.vertexCount = positions.length / 3;
    const indices = this.parseIndices();
    this.parseTextures();
    this.parseMaterials();
    this.parseBones();
    this.parseMorphs();
    this.skipDisplayFrames();
    this.parseRigidbodies();
    this.parseJoints();
    this.computeInverseBind();
    return this.toModel(positions, normals, uvs, indices);
  }
  parseHeader() {
    const signature = this.getString(4);
    if (signature.slice(0, 3).toUpperCase() !== "PMX") {
      const head = signature.slice(0, 3).toUpperCase();
      if (head === "PMD") {
        throw new Error("This is a PMD file (MMD's older format). Convert it to PMX in PMXEditor first.");
      }
      throw new Error(`Not a PMX file (signature "${signature.replace(/[^\x20-\x7e]/g, "?")}")`);
    }
    const version = this.getFloat32();
    if (version < 2 || version > 2.2) {
      this.warn(`PMX version ${version} may not be fully supported`);
    }
    const globalsCount = this.getUint8();
    if (globalsCount < 8) {
      throw new Error(`Invalid globalsCount: ${globalsCount}, expected at least 8`);
    }
    this.encoding = this.getUint8();
    this.additionalVec4Count = this.getUint8();
    this.vertexIndexSize = this.getUint8();
    this.textureIndexSize = this.getUint8();
    this.materialIndexSize = this.getUint8();
    this.boneIndexSize = this.getUint8();
    this.morphIndexSize = this.getUint8();
    this.rigidBodyIndexSize = this.getUint8();
    if (globalsCount > 8) {
      for (let i = 8; i < globalsCount; i++) {
        this.getUint8();
      }
    }
    this.decoder = new TextDecoder(this.encoding === 0 ? "utf-16le" : "utf-8");
    this.getText();
    this.getText();
    this.getText();
    this.getText();
  }
  parseVertices() {
    const count = this.getInt32();
    const positions = [];
    const normals = [];
    const uvs = [];
    const joints = new Uint16Array(count * 4);
    const weights = new Uint8Array(count * 4);
    for (let i = 0; i < count; i++) {
      const px = this.getFloat32();
      const py = this.getFloat32();
      const pz = this.getFloat32();
      positions.push(px, py, pz);
      const nx = this.getFloat32();
      const ny = this.getFloat32();
      const nz = this.getFloat32();
      normals.push(nx, ny, nz);
      const u = this.getFloat32();
      const v = this.getFloat32();
      uvs.push(u, v);
      this.offset += this.additionalVec4Count * 16;
      const type = this.getUint8();
      const base = i * 4;
      joints[base] = 0;
      joints[base + 1] = 0;
      joints[base + 2] = 0;
      joints[base + 3] = 0;
      weights[base] = 255;
      weights[base + 1] = 0;
      weights[base + 2] = 0;
      weights[base + 3] = 0;
      if (type === 0) {
        const j0 = this.getNonVertexIndex(this.boneIndexSize);
        joints[base] = j0 >= 0 ? j0 : 0;
      } else if (type === 1 || type === 3) {
        const j0 = this.getNonVertexIndex(this.boneIndexSize);
        const j1 = this.getNonVertexIndex(this.boneIndexSize);
        const w0f = this.getFloat32();
        const w0 = Math.max(0, Math.min(255, Math.round(w0f * 255)));
        const w1 = Math.max(0, Math.min(255, 255 - w0));
        joints[base] = j0 >= 0 ? j0 : 0;
        joints[base + 1] = j1 >= 0 ? j1 : 0;
        weights[base] = w0;
        weights[base + 1] = w1;
        if (type === 3) {
          this.offset += 36;
        }
      } else if (type === 2 || type === 4) {
        let sum = 0;
        for (let k = 0; k < 4; k++) {
          const j = this.getNonVertexIndex(this.boneIndexSize);
          joints[base + k] = j >= 0 ? j : 0;
        }
        const wf = [this.getFloat32(), this.getFloat32(), this.getFloat32(), this.getFloat32()];
        const ws = wf.map((x) => Math.max(0, Math.min(1, x)));
        const w8 = ws.map((x) => Math.round(x * 255));
        sum = w8[0] + w8[1] + w8[2] + w8[3];
        if (sum === 0) {
          weights[base] = 255;
        } else {
          const scale = 255 / sum;
          let accum = 0;
          for (let k = 0; k < 3; k++) {
            const v2 = Math.max(0, Math.min(255, Math.round(w8[k] * scale)));
            weights[base + k] = v2;
            accum += v2;
          }
          weights[base + 3] = Math.max(0, Math.min(255, 255 - accum));
        }
      } else {
        throw new Error(`Invalid bone weight type: ${type}`);
      }
      this.offset += 4;
    }
    this.joints0 = joints;
    this.weights0 = weights;
    return { positions, normals, uvs };
  }
  // (removed) skipBoneWeight – replaced by inline parsing
  parseIndices() {
    const count = this.getInt32();
    const indices = [];
    for (let i = 0; i < count; i++) {
      indices.push(this.getIndex(this.vertexIndexSize));
    }
    return indices;
  }
  parseTextures() {
    try {
      const count = this.getInt32();
      this.textures = [];
      for (let i = 0; i < count; i++) {
        const textureName = this.getText();
        this.textures.push({
          path: textureName,
          name: textureName.split("/").pop() || textureName
          // Extract filename
        });
      }
    } catch (error) {
      console.error("Error parsing textures:", error);
      this.textures = [];
    }
  }
  parseMaterials() {
    try {
      const count = this.getInt32();
      this.materials = [];
      for (let i = 0; i < count; i++) {
        const name = this.getText();
        this.getText();
        const diffuse = [this.getFloat32(), this.getFloat32(), this.getFloat32(), this.getFloat32()];
        const specular = [this.getFloat32(), this.getFloat32(), this.getFloat32()];
        const shininess = this.getFloat32();
        const ambient = [this.getFloat32(), this.getFloat32(), this.getFloat32()];
        const flag = this.getUint8();
        const edgeColor = [
          this.getFloat32(),
          this.getFloat32(),
          this.getFloat32(),
          this.getFloat32()
        ];
        const edgeSize = this.getFloat32();
        const textureIndex = this.getNonVertexIndex(this.textureIndexSize);
        const sphereTextureIndex = this.getNonVertexIndex(this.textureIndexSize);
        const sphereTextureMode = this.getUint8();
        const isSharedToonTexture = this.getUint8() === 1;
        const toonTextureIndex = isSharedToonTexture ? this.getUint8() : this.getNonVertexIndex(this.textureIndexSize);
        this.getText();
        const vertexCount = this.getInt32();
        const mat = {
          name,
          diffuse,
          specular,
          ambient,
          shininess,
          diffuseTextureIndex: textureIndex,
          normalTextureIndex: -1,
          // Not used in basic PMX
          sphereTextureIndex,
          sphereMode: sphereTextureMode,
          toonTextureIndex,
          sharedToon: isSharedToonTexture,
          edgeFlag: flag,
          edgeColor,
          edgeSize,
          vertexCount
        };
        this.materials.push(mat);
      }
    } catch (error) {
      console.error("Error parsing materials:", error);
      this.materials = [];
    }
  }
  parseBones() {
    try {
      const count = this.getInt32();
      const bones = [];
      const abs = new Array(count);
      const FLAG_TAIL_IS_BONE = 1;
      const FLAG_IK = 32;
      const FLAG_APPEND_ROTATE = 256;
      const FLAG_APPEND_MOVE = 512;
      const FLAG_AXIS_LIMIT = 1024;
      const FLAG_LOCAL_AXIS = 2048;
      const FLAG_EXTERNAL_PARENT = 8192;
      for (let i = 0; i < count; i++) {
        const name = this.getText();
        this.getText();
        const x = this.getFloat32();
        const y = this.getFloat32();
        const z = this.getFloat32();
        const parentIndex = this.getNonVertexIndex(this.boneIndexSize);
        this.getInt32();
        const flags = this.getUint16();
        if ((flags & FLAG_TAIL_IS_BONE) !== 0) {
          this.getNonVertexIndex(this.boneIndexSize);
        } else {
          this.getFloat32();
          this.getFloat32();
          this.getFloat32();
        }
        let appendParent = void 0;
        let appendRatio = void 0;
        let appendRotate = false;
        let appendMove = false;
        if ((flags & (FLAG_APPEND_ROTATE | FLAG_APPEND_MOVE)) !== 0) {
          appendParent = this.getNonVertexIndex(this.boneIndexSize);
          appendRatio = this.getFloat32();
          appendRotate = (flags & FLAG_APPEND_ROTATE) !== 0;
          appendMove = (flags & FLAG_APPEND_MOVE) !== 0;
        }
        if ((flags & FLAG_AXIS_LIMIT) !== 0) {
          this.getFloat32();
          this.getFloat32();
          this.getFloat32();
        }
        if ((flags & FLAG_LOCAL_AXIS) !== 0) {
          this.getFloat32();
          this.getFloat32();
          this.getFloat32();
          this.getFloat32();
          this.getFloat32();
          this.getFloat32();
        }
        if ((flags & FLAG_EXTERNAL_PARENT) !== 0) {
          this.getInt32();
        }
        let ikTargetIndex = void 0;
        let ikIteration = void 0;
        let ikLimitAngle = void 0;
        let ikLinks = void 0;
        if ((flags & FLAG_IK) !== 0) {
          ikTargetIndex = this.getNonVertexIndex(this.boneIndexSize);
          ikIteration = this.getInt32();
          ikLimitAngle = this.getFloat32();
          const linksCount = this.getInt32();
          ikLinks = [];
          for (let li = 0; li < linksCount; li++) {
            const linkBoneIndex = this.getNonVertexIndex(this.boneIndexSize);
            const hasLimit = this.getUint8() === 1;
            let minAngle = void 0;
            let maxAngle = void 0;
            if (hasLimit) {
              const minX = this.getFloat32();
              const minY = this.getFloat32();
              const minZ = this.getFloat32();
              const maxX = this.getFloat32();
              const maxY = this.getFloat32();
              const maxZ = this.getFloat32();
              minAngle = new Vec3(minX, minY, minZ);
              maxAngle = new Vec3(maxX, maxY, maxZ);
            }
            ikLinks.push({
              boneIndex: linkBoneIndex,
              hasLimit,
              minAngle,
              maxAngle
            });
          }
        }
        abs[i] = {
          name,
          parent: parentIndex,
          x,
          y,
          z,
          appendParent,
          appendRatio,
          appendRotate,
          appendMove,
          ikTargetIndex,
          ikIteration,
          ikLimitAngle,
          ikLinks
        };
      }
      for (let i = 0; i < count; i++) {
        const a = abs[i];
        const boneData = {
          name: a.name,
          parentIndex: a.parent,
          bindTranslation: a.parent >= 0 && a.parent < count ? [a.x - abs[a.parent].x, a.y - abs[a.parent].y, a.z - abs[a.parent].z] : [a.x, a.y, a.z],
          children: [],
          // Will be populated later when building skeleton
          appendParentIndex: a.appendParent,
          appendRatio: a.appendRatio,
          appendRotate: a.appendRotate,
          appendMove: a.appendMove,
          ikTargetIndex: a.ikTargetIndex,
          ikIteration: a.ikIteration,
          ikLimitAngle: a.ikLimitAngle,
          ikLinks: a.ikLinks
        };
        bones.push(boneData);
      }
      this.bones = bones;
    } catch (e) {
      this.warn("Error parsing bones:", e);
      this.bones = [];
    }
  }
  parseMorphs() {
    try {
      if (this.offset + 4 > this.view.buffer.byteLength) {
        this.morphs = [];
        return;
      }
      const count = this.getInt32();
      if (count < 0 || count > 1e5) {
        this.warn(`Suspicious morph count: ${count}`);
        this.morphs = [];
        return;
      }
      this.morphs = [];
      for (let i = 0; i < count; i++) {
        if (this.offset >= this.view.buffer.byteLength) {
          break;
        }
        try {
          const name = this.getText();
          this.getText();
          this.getUint8();
          const morphType = this.getUint8();
          const offsetCount = this.getInt32();
          const morph = {
            name,
            type: morphType,
            vertexOffsets: [],
            groupReferences: []
          };
          if (morphType === 1) {
            for (let j = 0; j < offsetCount; j++) {
              if (this.offset >= this.view.buffer.byteLength) {
                break;
              }
              const vertexIndex = this.getIndex(this.vertexIndexSize);
              const x = this.getFloat32();
              const y = this.getFloat32();
              const z = this.getFloat32();
              if (vertexIndex >= 0 && vertexIndex < this.vertexCount) {
                morph.vertexOffsets.push({
                  vertexIndex,
                  positionOffset: [x, y, z]
                });
              }
            }
          } else if (morphType === 0) {
            for (let j = 0; j < offsetCount; j++) {
              if (this.offset >= this.view.buffer.byteLength) {
                break;
              }
              const morphIndex = this.getNonVertexIndex(this.morphIndexSize);
              const ratio = this.getFloat32();
              if (morphIndex >= 0) {
                morph.groupReferences.push({
                  morphIndex,
                  ratio
                });
              }
            }
          } else {
            for (let j = 0; j < offsetCount; j++) {
              if (this.offset >= this.view.buffer.byteLength) {
                break;
              }
              if (morphType === 2) {
                this.getNonVertexIndex(this.boneIndexSize);
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
              } else if (morphType >= 3 && morphType <= 7) {
                this.getIndex(this.vertexIndexSize);
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
              } else if (morphType === 8) {
                this.getNonVertexIndex(this.materialIndexSize);
                this.getUint8();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
              } else if (morphType === 9) {
                this.getNonVertexIndex(this.morphIndexSize);
                this.getFloat32();
              } else if (morphType === 10) {
                this.getNonVertexIndex(this.rigidBodyIndexSize);
                this.getUint8();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
                this.getFloat32();
              }
            }
          }
          this.morphs.push(morph);
        } catch (e) {
          this.warn(`Error reading morph ${i}:`, e);
        }
      }
    } catch (e) {
      this.warn("Error parsing morphs:", e);
      this.morphs = [];
    }
  }
  skipDisplayFrames() {
    try {
      if (this.offset + 4 > this.view.buffer.byteLength) {
        return false;
      }
      const count = this.getInt32();
      if (count < 0 || count > 1e5) {
        this.offset -= 4;
        return false;
      }
      for (let i = 0; i < count; i++) {
        if (this.offset >= this.view.buffer.byteLength) {
          return false;
        }
        try {
          this.getText();
          this.getText();
          this.getUint8();
          const elementCount = this.getInt32();
          for (let j = 0; j < elementCount; j++) {
            if (this.offset >= this.view.buffer.byteLength) {
              return false;
            }
            const elementType = this.getUint8();
            if (elementType === 0) {
              this.getNonVertexIndex(this.boneIndexSize);
            } else if (elementType === 1) {
              this.getNonVertexIndex(this.morphIndexSize);
            }
          }
        } catch (e) {
          this.warn(`Error reading display frame ${i}:`, e);
          return false;
        }
      }
      return true;
    } catch (e) {
      this.warn("Error skipping display frames:", e);
      return false;
    }
  }
  parseRigidbodies() {
    try {
      if (this.offset + 4 > this.view.buffer.byteLength) {
        this.warn("Not enough bytes for rigidbody count");
        this.rigidbodies = [];
        return;
      }
      const count = this.getInt32();
      if (count < 0 || count > 1e4) {
        this.warn(`Suspicious rigidbody count: ${count}`);
        this.rigidbodies = [];
        return;
      }
      this.rigidbodies = [];
      for (let i = 0; i < count; i++) {
        try {
          if (this.offset >= this.view.buffer.byteLength) {
            this.warn(`Reached end of buffer while reading rigidbody ${i} of ${count}`);
            break;
          }
          const name = this.getText();
          const englishName = this.getText();
          const boneIndex = this.getNonVertexIndex(this.boneIndexSize);
          const group = this.getUint8();
          const collisionMask = this.getUint16();
          const shape = this.getUint8();
          const sizeX = this.getFloat32();
          const sizeY = this.getFloat32();
          const sizeZ = this.getFloat32();
          const posX = this.getFloat32();
          const posY = this.getFloat32();
          const posZ = this.getFloat32();
          const rotX = this.getFloat32();
          const rotY = this.getFloat32();
          const rotZ = this.getFloat32();
          const mass = this.getFloat32();
          const linearDamping = this.getFloat32();
          const angularDamping = this.getFloat32();
          const restitution = this.getFloat32();
          const friction = this.getFloat32();
          const mode = this.getUint8();
          this.rigidbodies.push({
            name,
            englishName,
            boneIndex,
            group,
            collisionMask,
            shape,
            size: new Vec3(sizeX, sizeY, sizeZ),
            shapePosition: new Vec3(posX, posY, posZ),
            shapeRotation: new Vec3(rotX, rotY, rotZ),
            mass,
            linearDamping,
            angularDamping,
            restitution,
            friction,
            type: mode === 0 ? RigidbodyType.Static : RigidbodyType.Dynamic,
            aligned: mode === 2,
            bodyOffsetMatrixInverse: Mat4.identity()
          });
        } catch (e) {
          this.warn(`Error reading rigidbody ${i} of ${count}:`, e);
          break;
        }
      }
    } catch (e) {
      this.warn("Error parsing rigidbodies:", e);
      this.rigidbodies = [];
    }
  }
  parseJoints() {
    try {
      if (this.offset + 4 > this.view.buffer.byteLength) {
        this.warn("Not enough bytes for joint count");
        this.joints = [];
        return;
      }
      const count = this.getInt32();
      if (count < 0 || count > 1e4) {
        this.warn(`Suspicious joint count: ${count}`);
        this.joints = [];
        return;
      }
      this.joints = [];
      for (let i = 0; i < count; i++) {
        try {
          if (this.offset >= this.view.buffer.byteLength) {
            this.warn(`Reached end of buffer while reading joint ${i} of ${count}`);
            break;
          }
          const name = this.getText();
          const englishName = this.getText();
          const type = this.getUint8();
          const rigidbodyIndexA = this.getNonVertexIndex(this.rigidBodyIndexSize);
          const rigidbodyIndexB = this.getNonVertexIndex(this.rigidBodyIndexSize);
          const posX = this.getFloat32();
          const posY = this.getFloat32();
          const posZ = this.getFloat32();
          const rotX = this.getFloat32();
          const rotY = this.getFloat32();
          const rotZ = this.getFloat32();
          const posMinX = this.getFloat32();
          const posMinY = this.getFloat32();
          const posMinZ = this.getFloat32();
          const posMaxX = this.getFloat32();
          const posMaxY = this.getFloat32();
          const posMaxZ = this.getFloat32();
          const rotMinX = this.getFloat32();
          const rotMinY = this.getFloat32();
          const rotMinZ = this.getFloat32();
          const rotMaxX = this.getFloat32();
          const rotMaxY = this.getFloat32();
          const rotMaxZ = this.getFloat32();
          const springPosX = this.getFloat32();
          const springPosY = this.getFloat32();
          const springPosZ = this.getFloat32();
          const springRotX = this.getFloat32();
          const springRotY = this.getFloat32();
          const springRotZ = this.getFloat32();
          this.joints.push({
            name,
            englishName,
            type,
            rigidbodyIndexA,
            rigidbodyIndexB,
            position: new Vec3(posX, posY, posZ),
            rotation: new Vec3(rotX, rotY, rotZ),
            // Store as Vec3 (Euler angles)
            positionMin: new Vec3(posMinX, posMinY, posMinZ),
            positionMax: new Vec3(posMaxX, posMaxY, posMaxZ),
            rotationMin: new Vec3(rotMinX, rotMinY, rotMinZ),
            // Store as Vec3 (Euler angles)
            rotationMax: new Vec3(rotMaxX, rotMaxY, rotMaxZ),
            // Store as Vec3 (Euler angles)
            springPosition: new Vec3(springPosX, springPosY, springPosZ),
            springRotation: new Vec3(springRotX, springRotY, springRotZ)
            // Store as Vec3 (stiffness values)
          });
        } catch (e) {
          this.warn(`Error reading joint ${i} of ${count}:`, e);
          break;
        }
      }
    } catch (e) {
      this.warn("Error parsing joints:", e);
      this.joints = [];
    }
  }
  computeInverseBind() {
    if (!this.bones || this.bones.length === 0) {
      this.inverseBindMatrices = new Float32Array(0);
      return;
    }
    const n = this.bones.length;
    const world = new Array(n).fill(null);
    const inv = new Float32Array(n * 16);
    const computeWorld = (i) => {
      if (world[i])
        return world[i];
      const bone = this.bones[i];
      const local = Mat4.identity().translateInPlace(bone.bindTranslation[0], bone.bindTranslation[1], bone.bindTranslation[2]);
      let w;
      if (bone.parentIndex >= 0 && bone.parentIndex < n) {
        w = computeWorld(bone.parentIndex).multiply(local);
      } else {
        w = local;
      }
      world[i] = w;
      return w;
    };
    for (let i = 0; i < n; i++) {
      const w = computeWorld(i);
      const invm = Mat4.identity().translateInPlace(-w.values[12], -w.values[13], -w.values[14]);
      inv.set(invm.values, i * 16);
    }
    this.inverseBindMatrices = inv;
  }
  toModel(positions, normals, uvs, indices) {
    const vertexData = new Float32Array(this.vertexCount * 8);
    for (let i = 0; i < this.vertexCount; i++) {
      const pi = i * 3;
      const ui = i * 2;
      const vi = i * 8;
      vertexData[vi] = positions[pi];
      vertexData[vi + 1] = positions[pi + 1];
      vertexData[vi + 2] = positions[pi + 2];
      vertexData[vi + 3] = normals[pi];
      vertexData[vi + 4] = normals[pi + 1];
      vertexData[vi + 5] = normals[pi + 2];
      vertexData[vi + 6] = uvs[ui];
      vertexData[vi + 7] = uvs[ui + 1];
    }
    const indexData = new Uint32Array(indices);
    const skeleton = {
      bones: this.bones.length > 0 ? this.bones : [],
      inverseBindMatrices: this.inverseBindMatrices || new Float32Array(0)
    };
    let skinning;
    if (this.joints0 && this.weights0) {
      const boneCount = this.bones.length;
      const joints = this.joints0;
      const weights = this.weights0;
      for (let i = 0; i < joints.length; i += 4) {
        let validWeightSum = 0;
        let validCount = 0;
        for (let k = 0; k < 4; k++) {
          const j = joints[i + k];
          if (j < 0 || j >= boneCount) {
            weights[i + k] = 0;
            if (j < 0) {
              joints[i + k] = 0;
            } else {
              joints[i + k] = boneCount > 0 ? boneCount - 1 : 0;
            }
          } else {
            validWeightSum += weights[i + k];
            validCount++;
          }
        }
        if (validWeightSum === 0 || validCount === 0) {
          weights[i] = 255;
          weights[i + 1] = 0;
          weights[i + 2] = 0;
          weights[i + 3] = 0;
          joints[i] = boneCount > 0 ? 0 : 0;
          joints[i + 1] = 0;
          joints[i + 2] = 0;
          joints[i + 3] = 0;
        } else if (validWeightSum !== 255) {
          const scale = 255 / validWeightSum;
          let accum = 0;
          for (let k = 0; k < 3; k++) {
            if (joints[i + k] >= 0 && joints[i + k] < boneCount) {
              const v = Math.max(0, Math.min(255, Math.round(weights[i + k] * scale)));
              weights[i + k] = v;
              accum += v;
            } else {
              weights[i + k] = 0;
            }
          }
          if (joints[i + 3] >= 0 && joints[i + 3] < boneCount) {
            weights[i + 3] = Math.max(0, Math.min(255, 255 - accum));
          } else {
            weights[i + 3] = 0;
            if (accum < 255) {
              for (let k = 2; k >= 0; k--) {
                if (joints[i + k] >= 0 && joints[i + k] < boneCount && weights[i + k] > 0) {
                  weights[i + k] = Math.min(255, weights[i + k] + (255 - accum));
                  break;
                }
              }
            }
          }
          const finalSum = weights[i] + weights[i + 1] + weights[i + 2] + weights[i + 3];
          if (finalSum !== 255) {
            const diff = 255 - finalSum;
            let maxIdx = 0;
            let maxWeight = weights[i];
            for (let k = 1; k < 4; k++) {
              if (weights[i + k] > maxWeight && joints[i + k] >= 0 && joints[i + k] < boneCount) {
                maxWeight = weights[i + k];
                maxIdx = k;
              }
            }
            if (joints[i + maxIdx] >= 0 && joints[i + maxIdx] < boneCount) {
              weights[i + maxIdx] = Math.max(0, Math.min(255, weights[i + maxIdx] + diff));
            }
          }
        }
      }
      skinning = { joints, weights };
    } else {
      const joints = new Uint16Array(this.vertexCount * 4);
      const weights = new Uint8Array(this.vertexCount * 4);
      for (let i = 0; i < this.vertexCount; i++) {
        joints[i * 4] = 0;
        weights[i * 4] = 255;
      }
      skinning = { joints, weights };
    }
    const morphing = {
      morphs: this.morphs
    };
    return new Model(vertexData, indexData, this.textures, this.materials, skeleton, skinning, morphing, this.rigidbodies, this.joints, this.warnings);
  }
  getUint8() {
    if (this.offset >= this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    return this.view.getUint8(this.offset++);
  }
  getUint16() {
    if (this.offset + 2 > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + 2 exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    const v = this.view.getUint16(this.offset, true);
    this.offset += 2;
    return v;
  }
  // Vertex index: 1->uint8, 2->uint16, 4->int32
  getVertexIndex(size) {
    if (size === 1)
      return this.getUint8();
    if (size === 2) {
      const v = this.view.getUint16(this.offset, true);
      this.offset += 2;
      return v;
    }
    return this.getInt32();
  }
  // Non-vertex indices (texture/material/bone/morph/rigid): 1->int8, 2->int16, 4->int32
  getNonVertexIndex(size) {
    if (size === 1) {
      const v = this.view.getInt8(this.offset);
      this.offset += 1;
      return v;
    }
    if (size === 2) {
      const v = this.view.getInt16(this.offset, true);
      this.offset += 2;
      return v;
    }
    return this.getInt32();
  }
  getInt32() {
    if (this.offset + 4 > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + 4 exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    const v = this.view.getInt32(this.offset, true);
    this.offset += 4;
    return v;
  }
  getFloat32() {
    if (this.offset + 4 > this.view.buffer.byteLength) {
      throw new RangeError(`Offset ${this.offset} + 4 exceeds buffer bounds ${this.view.buffer.byteLength}`);
    }
    const v = this.view.getFloat32(this.offset, true);
    this.offset += 4;
    return v;
  }
  getString(len) {
    const bytes = new Uint8Array(this.view.buffer, this.view.byteOffset + this.offset, len);
    this.offset += len;
    return String.fromCharCode(...bytes);
  }
  getText() {
    const len = this.getInt32();
    if (len <= 0)
      return "";
    if (this.offset + len > this.view.byteLength) {
      throw new RangeError(`String length ${len} exceeds buffer bounds at offset ${this.offset - 4}`);
    }
    let bytes = new Uint8Array(this.view.buffer, this.view.byteOffset + this.offset, len);
    this.offset += len;
    if (this.encoding === 0 && len % 2 === 1)
      bytes = bytes.subarray(0, len - 1);
    return this.decoder.decode(bytes);
  }
  getIndex(size) {
    return this.getVertexIndex(size);
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/dfg_lut.js
var BRDF_LUT_SIZE = 64;
var BAKE_SAMPLE_COUNT = 32;
var BRDF_LUT_BAKE_WGSL = (
  /* wgsl */
  `
const LUT_SIZE: f32 = ${BRDF_LUT_SIZE}.0;
const SAMPLE_COUNT: u32 = ${BAKE_SAMPLE_COUNT}u;
const M_2PI: f32 = 6.283185307179586;

// Temp LTC magnitude source (rg16float, uploaded from eevee_lut.c ltc_mag_ggx).
// Sampled 1:1 by pixel \u2014 bake coord mapping matches runtime sample coord mapping.
@group(0) @binding(0) var ltcSrc: texture_2d<f32>;

@vertex fn vs(@builtin(vertex_index) vid: u32) -> @builtin(position) vec4f {
  let x = f32((vid << 1u) & 2u) * 2.0 - 1.0;
  let y = f32(vid & 2u) * 2.0 - 1.0;
  return vec4f(x, y, 0.0, 1.0);
}

fn orthonormal_basis(N: vec3f) -> mat2x3f {
  let up = select(vec3f(1.0, 0.0, 0.0), vec3f(0.0, 0.0, 1.0), abs(N.z) < 0.99999);
  let T = normalize(cross(up, N));
  let B = cross(N, T);
  return mat2x3f(T, B);
}

fn sample_ggx_vndf(rand: vec3f, alpha: f32, Vt: vec3f) -> vec3f {
  let Vh = normalize(vec3f(alpha * Vt.xy, Vt.z));
  let tb = orthonormal_basis(Vh);
  let Th = tb[0];
  let Bh = tb[1];
  let r = sqrt(rand.x);
  let x = r * rand.y;
  var y = r * rand.z;
  let s = 0.5 * (1.0 + Vh.z);
  y = (1.0 - s) * sqrt(1.0 - x * x) + s * y;
  let z = sqrt(saturate(1.0 - x * x - y * y));
  let Hh = x * Th + y * Bh + z * Vh;
  return normalize(vec3f(alpha * Hh.xy, saturate(Hh.z)));
}

fn G1_Smith_GGX_opti(NX: f32, a2: f32) -> f32 {
  return NX + sqrt(NX * (NX - NX * a2) + a2);
}

fn F_eta(eta: f32, cos_theta: f32) -> f32 {
  let c = abs(cos_theta);
  var g = eta * eta - 1.0 + c * c;
  if (g > 0.0) {
    g = sqrt(g);
    let A = (g - c) / (g + c);
    let B = (c * (g + c) - 1.0) / (c * (g - c) + 1.0);
    return 0.5 * A * A * (1.0 + B * B);
  }
  return 1.0;
}

fn f0_from_ior(eta: f32) -> f32 {
  let A = (eta - 1.0) / (eta + 1.0);
  return A * A;
}

fn F_color_blend_zero(eta: f32, fresnel: f32) -> f32 {
  let f0 = f0_from_ior(eta);
  return saturate((fresnel - f0) / (1.0 - f0));
}

@fragment fn fs(@builtin(position) frag: vec4f) -> @location(0) vec4f {
  let y_uv = floor(frag.y) / (LUT_SIZE - 1.0);
  let x_uv = floor(frag.x) / (LUT_SIZE - 1.0);

  let NV = clamp(1.0 - y_uv * y_uv, 1e-4, 0.9999);
  let a = max(x_uv, 1e-4);
  let a2 = clamp(a * a, 1e-4, 0.9999);

  let V = vec3f(sqrt(1.0 - NV * NV), 0.0, NV);

  let eta = (2.0 / (1.0 - sqrt(0.08 * 1.0))) - 1.0;

  var brdf_accum = 0.0;
  var fresnel_accum = 0.0;
  let sc_f = f32(SAMPLE_COUNT);
  for (var j: u32 = 0u; j < SAMPLE_COUNT; j = j + 1u) {
    for (var i: u32 = 0u; i < SAMPLE_COUNT; i = i + 1u) {
      let ix = (f32(i) + 0.5) / sc_f;
      let iy = (f32(j) + 0.5) / sc_f;
      let Xi = vec3f(ix, cos(iy * M_2PI), sin(iy * M_2PI));

      let H = sample_ggx_vndf(Xi, a, V);
      let L = -reflect(V, H);
      let NL = L.z;
      if (NL > 0.0) {
        let NH = max(H.z, 0.0);
        let VH = max(dot(V, H), 0.0);

        let G1v = G1_Smith_GGX_opti(NV, a2);
        let G1l = G1_Smith_GGX_opti(NL, a2);
        let G_smith = 4.0 * NV * NL / (G1v * G1l);

        let brdf = (G_smith * VH) / (NH * NV);

        let fresnel = F_eta(eta, VH);
        let Fc = F_color_blend_zero(eta, fresnel);

        brdf_accum = brdf_accum + (1.0 - Fc) * brdf;
        fresnel_accum = fresnel_accum + Fc * brdf;
      }
    }
  }
  let n2 = sc_f * sc_f;
  let dfg = vec2f(brdf_accum / n2, fresnel_accum / n2);
  // Pack preloaded LTC magnitude at matching (roughness, sqrt(1-NV)) pixel.
  let ltc = textureLoad(ltcSrc, vec2i(i32(frag.x), i32(frag.y)), 0).rg;
  return vec4f(dfg, ltc);
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/ltc_mag_lut.js
var LTC_MAG_LUT_SIZE = 64;
var LTC_MAG_LUT_DATA = new Float32Array([
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999998,
  0,
  0.999994,
  0,
  0.999989,
  0,
  0.999973,
  0,
  0.999947,
  0,
  0.999894,
  1e-6,
  0.999798,
  1e-6,
  0.999617,
  3e-6,
  0.999234,
  8e-6,
  0.998258,
  15e-6,
  0.99504,
  27e-6,
  0.980816,
  24e-6,
  0.967553,
  2e-6,
  0.966877,
  4e-6,
  0.965752,
  7e-6,
  0.96382,
  13e-6,
  0.960306,
  2e-5,
  0.953619,
  28e-6,
  0.941103,
  28e-6,
  0.926619,
  16e-6,
  0.920983,
  24e-6,
  0.912293,
  31e-6,
  0.899277,
  35e-6,
  0.880884,
  26e-6,
  0.870399,
  34e-6,
  0.856138,
  39e-6,
  0.837436,
  37e-6,
  0.820973,
  39e-6,
  0.803583,
  43e-6,
  0.782168,
  4e-5,
  0.764107,
  45e-6,
  0.743092,
  46e-6,
  0.721626,
  46e-6,
  0.700375,
  48e-6,
  0.677334,
  46e-6,
  0.655702,
  48e-6,
  0.632059,
  46e-6,
  0.610125,
  48e-6,
  0.58653,
  46e-6,
  0.564508,
  48e-6,
  0.541405,
  46e-6,
  0.519556,
  46e-6,
  0.497292,
  45e-6,
  0.475898,
  45e-6,
  0.454722,
  43e-6,
  0.434042,
  42e-6,
  0.414126,
  41e-6,
  0.394387,
  4e-5,
  0.375841,
  39e-6,
  0.357219,
  37e-6,
  0.340084,
  37e-6,
  0.322714,
  34e-6,
  0.306974,
  34e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999996,
  0,
  0.999991,
  0,
  0.999983,
  0,
  0.999968,
  0,
  0.99994,
  0,
  0.999891,
  1e-6,
  0.999797,
  1e-6,
  0.999617,
  3e-6,
  0.999227,
  8e-6,
  0.998239,
  16e-6,
  0.994937,
  27e-6,
  0.980225,
  21e-6,
  0.967549,
  2e-6,
  0.966865,
  4e-6,
  0.965739,
  8e-6,
  0.963794,
  13e-6,
  0.960244,
  21e-6,
  0.953495,
  28e-6,
  0.940876,
  27e-6,
  0.926569,
  16e-6,
  0.920905,
  24e-6,
  0.912169,
  32e-6,
  0.899095,
  35e-6,
  0.882209,
  29e-6,
  0.870272,
  34e-6,
  0.855977,
  39e-6,
  0.837431,
  37e-6,
  0.820826,
  4e-5,
  0.803408,
  44e-6,
  0.782838,
  42e-6,
  0.763941,
  45e-6,
  0.742904,
  46e-6,
  0.721463,
  46e-6,
  0.700197,
  48e-6,
  0.677501,
  47e-6,
  0.655527,
  48e-6,
  0.6324,
  48e-6,
  0.609964,
  48e-6,
  0.586839,
  48e-6,
  0.564353,
  48e-6,
  0.541589,
  47e-6,
  0.519413,
  46e-6,
  0.497337,
  45e-6,
  0.475797,
  45e-6,
  0.454659,
  44e-6,
  0.434065,
  42e-6,
  0.414018,
  41e-6,
  0.39455,
  4e-5,
  0.375742,
  39e-6,
  0.357501,
  38e-6,
  0.339996,
  37e-6,
  0.323069,
  35e-6,
  0.306897,
  34e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999995,
  0,
  0.999991,
  0,
  0.999981,
  0,
  0.999967,
  0,
  0.999938,
  0,
  0.999886,
  1e-6,
  0.999792,
  2e-6,
  0.999608,
  4e-6,
  0.999209,
  8e-6,
  0.998179,
  17e-6,
  0.994605,
  27e-6,
  0.979468,
  17e-6,
  0.967529,
  2e-6,
  0.966836,
  5e-6,
  0.96569,
  8e-6,
  0.963706,
  14e-6,
  0.960063,
  22e-6,
  0.953113,
  29e-6,
  0.940192,
  25e-6,
  0.927731,
  2e-5,
  0.920669,
  25e-6,
  0.911799,
  32e-6,
  0.89857,
  34e-6,
  0.883283,
  32e-6,
  0.86989,
  36e-6,
  0.855483,
  4e-5,
  0.837987,
  39e-6,
  0.820546,
  41e-6,
  0.802878,
  44e-6,
  0.783402,
  44e-6,
  0.763439,
  46e-6,
  0.742925,
  47e-6,
  0.721633,
  48e-6,
  0.69985,
  48e-6,
  0.67783,
  49e-6,
  0.655126,
  49e-6,
  0.632697,
  5e-5,
  0.609613,
  49e-6,
  0.587098,
  49e-6,
  0.564119,
  48e-6,
  0.541813,
  48e-6,
  0.519342,
  47e-6,
  0.497514,
  47e-6,
  0.475879,
  46e-6,
  0.454789,
  45e-6,
  0.434217,
  44e-6,
  0.414086,
  42e-6,
  0.394744,
  41e-6,
  0.375782,
  4e-5,
  0.357707,
  39e-6,
  0.340038,
  37e-6,
  0.323284,
  36e-6,
  0.306954,
  34e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999993,
  0,
  0.999988,
  0,
  0.999979,
  0,
  0.999962,
  0,
  0.999933,
  0,
  0.999881,
  1e-6,
  0.999783,
  2e-6,
  0.999594,
  4e-6,
  0.999178,
  9e-6,
  0.998073,
  18e-6,
  0.993993,
  28e-6,
  0.979982,
  15e-6,
  0.968145,
  4e-6,
  0.966786,
  5e-6,
  0.965611,
  9e-6,
  0.963557,
  16e-6,
  0.959752,
  24e-6,
  0.952461,
  29e-6,
  0.940193,
  24e-6,
  0.929042,
  23e-6,
  0.920266,
  27e-6,
  0.911178,
  34e-6,
  0.897873,
  33e-6,
  0.884053,
  35e-6,
  0.869455,
  38e-6,
  0.854655,
  4e-5,
  0.838347,
  42e-6,
  0.820693,
  44e-6,
  0.802277,
  45e-6,
  0.783634,
  47e-6,
  0.763159,
  48e-6,
  0.742914,
  49e-6,
  0.721662,
  5e-5,
  0.699668,
  5e-5,
  0.677839,
  51e-6,
  0.655091,
  51e-6,
  0.632665,
  52e-6,
  0.609734,
  51e-6,
  0.587043,
  51e-6,
  0.564298,
  51e-6,
  0.541769,
  5e-5,
  0.519529,
  49e-6,
  0.497574,
  48e-6,
  0.476028,
  47e-6,
  0.454961,
  46e-6,
  0.434341,
  45e-6,
  0.414364,
  44e-6,
  0.394832,
  42e-6,
  0.376109,
  41e-6,
  0.35779,
  4e-5,
  0.340379,
  38e-6,
  0.323385,
  37e-6,
  0.307295,
  36e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999996,
  0,
  0.999992,
  0,
  0.999986,
  0,
  0.999975,
  0,
  0.999959,
  0,
  0.999927,
  0,
  0.999871,
  1e-6,
  0.999771,
  2e-6,
  0.999572,
  5e-6,
  0.999133,
  11e-6,
  0.997912,
  2e-5,
  0.993008,
  28e-6,
  0.980645,
  14e-6,
  0.970057,
  6e-6,
  0.966717,
  7e-6,
  0.965497,
  11e-6,
  0.96334,
  18e-6,
  0.959294,
  26e-6,
  0.951519,
  29e-6,
  0.940517,
  25e-6,
  0.93014,
  27e-6,
  0.91972,
  3e-5,
  0.910294,
  35e-6,
  0.897701,
  35e-6,
  0.884522,
  39e-6,
  0.869489,
  41e-6,
  0.853983,
  42e-6,
  0.838425,
  45e-6,
  0.820656,
  47e-6,
  0.801875,
  48e-6,
  0.783521,
  51e-6,
  0.763131,
  51e-6,
  0.74261,
  52e-6,
  0.72148,
  53e-6,
  0.699696,
  54e-6,
  0.677592,
  54e-6,
  0.65525,
  55e-6,
  0.632452,
  54e-6,
  0.609903,
  54e-6,
  0.586928,
  54e-6,
  0.564464,
  54e-6,
  0.541801,
  52e-6,
  0.519681,
  52e-6,
  0.497685,
  51e-6,
  0.47622,
  5e-5,
  0.455135,
  49e-6,
  0.4346,
  47e-6,
  0.414564,
  46e-6,
  0.395165,
  44e-6,
  0.376333,
  43e-6,
  0.358197,
  42e-6,
  0.34064,
  4e-5,
  0.323816,
  39e-6,
  0.307581,
  37e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999994,
  0,
  0.99999,
  0,
  0.999984,
  0,
  0.999972,
  0,
  0.999952,
  0,
  0.999919,
  1e-6,
  0.99986,
  1e-6,
  0.999753,
  3e-6,
  0.999546,
  6e-6,
  0.999074,
  13e-6,
  0.997671,
  23e-6,
  0.991504,
  26e-6,
  0.981148,
  13e-6,
  0.971965,
  9e-6,
  0.966624,
  8e-6,
  0.965344,
  14e-6,
  0.963048,
  21e-6,
  0.958673,
  29e-6,
  0.950262,
  28e-6,
  0.940836,
  27e-6,
  0.930996,
  31e-6,
  0.919848,
  35e-6,
  0.909136,
  37e-6,
  0.897554,
  38e-6,
  0.884691,
  43e-6,
  0.869414,
  45e-6,
  0.853462,
  45e-6,
  0.838187,
  5e-5,
  0.820381,
  5e-5,
  0.801844,
  52e-6,
  0.783061,
  54e-6,
  0.763205,
  55e-6,
  0.742362,
  56e-6,
  0.721393,
  57e-6,
  0.699676,
  58e-6,
  0.677395,
  58e-6,
  0.655208,
  59e-6,
  0.632451,
  58e-6,
  0.609839,
  58e-6,
  0.587093,
  58e-6,
  0.564467,
  57e-6,
  0.542043,
  56e-6,
  0.519826,
  55e-6,
  0.497952,
  54e-6,
  0.476477,
  53e-6,
  0.455412,
  51e-6,
  0.434926,
  5e-5,
  0.4149,
  49e-6,
  0.395552,
  47e-6,
  0.376712,
  45e-6,
  0.358622,
  44e-6,
  0.341048,
  42e-6,
  0.324262,
  41e-6,
  0.308013,
  39e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999995,
  0,
  0.999994,
  0,
  0.999988,
  0,
  0.999979,
  0,
  0.999965,
  0,
  0.999945,
  0,
  0.999908,
  1e-6,
  0.999846,
  2e-6,
  0.999733,
  4e-6,
  0.999511,
  8e-6,
  0.998993,
  16e-6,
  0.997326,
  27e-6,
  0.989706,
  21e-6,
  0.981713,
  13e-6,
  0.973636,
  11e-6,
  0.966509,
  1e-5,
  0.965149,
  17e-6,
  0.962669,
  25e-6,
  0.95786,
  32e-6,
  0.949334,
  28e-6,
  0.941041,
  3e-5,
  0.931575,
  36e-6,
  0.920102,
  4e-5,
  0.908002,
  38e-6,
  0.897269,
  43e-6,
  0.884559,
  48e-6,
  0.869161,
  48e-6,
  0.853342,
  51e-6,
  0.837633,
  54e-6,
  0.820252,
  55e-6,
  0.801872,
  58e-6,
  0.782418,
  59e-6,
  0.7631,
  61e-6,
  0.742183,
  61e-6,
  0.721098,
  63e-6,
  0.699512,
  63e-6,
  0.677372,
  64e-6,
  0.655059,
  63e-6,
  0.632567,
  64e-6,
  0.609784,
  63e-6,
  0.587237,
  63e-6,
  0.564525,
  62e-6,
  0.542181,
  61e-6,
  0.520017,
  6e-5,
  0.498204,
  58e-6,
  0.476742,
  57e-6,
  0.455803,
  55e-6,
  0.435251,
  54e-6,
  0.415374,
  52e-6,
  0.395921,
  5e-5,
  0.377253,
  49e-6,
  0.359021,
  47e-6,
  0.341637,
  45e-6,
  0.3247,
  43e-6,
  0.308625,
  42e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999996,
  0,
  0.999993,
  0,
  0.999989,
  0,
  0.999983,
  0,
  0.999974,
  0,
  0.999959,
  0,
  0.999936,
  0,
  0.999896,
  1e-6,
  0.99983,
  2e-6,
  0.999709,
  5e-6,
  0.999469,
  1e-5,
  0.998886,
  19e-6,
  0.996819,
  3e-5,
  0.988837,
  19e-6,
  0.982178,
  13e-6,
  0.975017,
  13e-6,
  0.967101,
  14e-6,
  0.964905,
  21e-6,
  0.96218,
  3e-5,
  0.956821,
  34e-6,
  0.948829,
  31e-6,
  0.941092,
  35e-6,
  0.931883,
  41e-6,
  0.920211,
  44e-6,
  0.907307,
  43e-6,
  0.89684,
  49e-6,
  0.884119,
  53e-6,
  0.869148,
  54e-6,
  0.853377,
  58e-6,
  0.836753,
  59e-6,
  0.820063,
  62e-6,
  0.801694,
  65e-6,
  0.782116,
  65e-6,
  0.762673,
  67e-6,
  0.742133,
  68e-6,
  0.720779,
  69e-6,
  0.699386,
  7e-5,
  0.67732,
  7e-5,
  0.654888,
  7e-5,
  0.632499,
  69e-6,
  0.609825,
  69e-6,
  0.587287,
  68e-6,
  0.564743,
  67e-6,
  0.542409,
  66e-6,
  0.520282,
  65e-6,
  0.498506,
  63e-6,
  0.477102,
  62e-6,
  0.456167,
  6e-5,
  0.435728,
  58e-6,
  0.415809,
  56e-6,
  0.396517,
  54e-6,
  0.377737,
  53e-6,
  0.359698,
  51e-6,
  0.342164,
  49e-6,
  0.325417,
  47e-6,
  0.309186,
  45e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999997,
  0,
  0.999994,
  0,
  0.999993,
  0,
  0.999987,
  0,
  0.999981,
  0,
  0.999969,
  0,
  0.999953,
  0,
  0.999925,
  1e-6,
  0.999881,
  1e-6,
  0.99981,
  3e-6,
  0.99968,
  7e-6,
  0.999418,
  13e-6,
  0.998748,
  23e-6,
  0.996066,
  33e-6,
  0.988379,
  18e-6,
  0.982567,
  14e-6,
  0.976097,
  15e-6,
  0.968475,
  18e-6,
  0.964606,
  25e-6,
  0.961564,
  35e-6,
  0.955517,
  36e-6,
  0.948381,
  34e-6,
  0.941095,
  41e-6,
  0.931923,
  48e-6,
  0.91996,
  48e-6,
  0.907419,
  5e-5,
  0.89618,
  56e-6,
  0.88337,
  59e-6,
  0.869046,
  62e-6,
  0.853278,
  66e-6,
  0.836091,
  66e-6,
  0.819644,
  7e-5,
  0.801246,
  71e-6,
  0.782031,
  74e-6,
  0.762066,
  75e-6,
  0.741964,
  77e-6,
  0.720554,
  77e-6,
  0.699098,
  78e-6,
  0.677189,
  77e-6,
  0.65484,
  78e-6,
  0.632496,
  77e-6,
  0.609908,
  76e-6,
  0.587312,
  75e-6,
  0.564938,
  74e-6,
  0.542577,
  73e-6,
  0.52062,
  71e-6,
  0.498819,
  69e-6,
  0.477555,
  68e-6,
  0.456568,
  65e-6,
  0.436278,
  64e-6,
  0.41637,
  61e-6,
  0.397144,
  59e-6,
  0.378412,
  57e-6,
  0.360376,
  55e-6,
  0.342906,
  53e-6,
  0.326136,
  51e-6,
  0.30997,
  48e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999994,
  0,
  0.999991,
  0,
  0.999985,
  0,
  0.999977,
  0,
  0.999964,
  0,
  0.999945,
  0,
  0.999912,
  1e-6,
  0.999866,
  2e-6,
  0.999786,
  4e-6,
  0.999647,
  9e-6,
  0.999356,
  16e-6,
  0.998563,
  28e-6,
  0.994928,
  34e-6,
  0.987999,
  18e-6,
  0.982893,
  16e-6,
  0.977044,
  18e-6,
  0.969972,
  23e-6,
  0.964237,
  31e-6,
  0.960791,
  41e-6,
  0.954292,
  37e-6,
  0.948052,
  4e-5,
  0.940938,
  48e-6,
  0.931689,
  55e-6,
  0.91987,
  54e-6,
  0.907665,
  59e-6,
  0.895281,
  64e-6,
  0.882621,
  66e-6,
  0.86873,
  71e-6,
  0.853008,
  74e-6,
  0.835944,
  76e-6,
  0.818949,
  8e-5,
  0.800951,
  81e-6,
  0.781847,
  84e-6,
  0.761649,
  85e-6,
  0.74152,
  86e-6,
  0.720495,
  87e-6,
  0.698742,
  87e-6,
  0.677096,
  87e-6,
  0.654782,
  86e-6,
  0.632335,
  86e-6,
  0.610031,
  85e-6,
  0.587457,
  84e-6,
  0.56513,
  82e-6,
  0.542877,
  8e-5,
  0.5209,
  79e-6,
  0.499291,
  77e-6,
  0.477971,
  74e-6,
  0.457221,
  72e-6,
  0.436803,
  7e-5,
  0.417083,
  68e-6,
  0.397749,
  65e-6,
  0.379177,
  63e-6,
  0.361061,
  6e-5,
  0.343713,
  58e-6,
  0.326894,
  55e-6,
  0.310816,
  53e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999999,
  0,
  0.999996,
  0,
  0.999992,
  0,
  0.999989,
  0,
  0.99998,
  0,
  0.999971,
  0,
  0.999955,
  0,
  0.999933,
  1e-6,
  0.999901,
  1e-6,
  0.999847,
  3e-6,
  0.999761,
  6e-6,
  0.999607,
  11e-6,
  0.999282,
  2e-5,
  0.99831,
  34e-6,
  0.993288,
  29e-6,
  0.987855,
  19e-6,
  0.983167,
  18e-6,
  0.977908,
  22e-6,
  0.971194,
  29e-6,
  0.963867,
  39e-6,
  0.95982,
  46e-6,
  0.953497,
  42e-6,
  0.947621,
  48e-6,
  0.940611,
  57e-6,
  0.931174,
  62e-6,
  0.919919,
  63e-6,
  0.907856,
  69e-6,
  0.894509,
  74e-6,
  0.881954,
  76e-6,
  0.868309,
  82e-6,
  0.852511,
  84e-6,
  0.835821,
  88e-6,
  0.817981,
  9e-5,
  0.800504,
  93e-6,
  0.78141,
  95e-6,
  0.761427,
  96e-6,
  0.74094,
  97e-6,
  0.720233,
  98e-6,
  0.698592,
  98e-6,
  0.676763,
  98e-6,
  0.654808,
  97e-6,
  0.632326,
  96e-6,
  0.610049,
  95e-6,
  0.58763,
  93e-6,
  0.565261,
  92e-6,
  0.543244,
  9e-5,
  0.521273,
  87e-6,
  0.499818,
  85e-6,
  0.478536,
  82e-6,
  0.457826,
  8e-5,
  0.437549,
  77e-6,
  0.41776,
  74e-6,
  0.39863,
  72e-6,
  0.379954,
  69e-6,
  0.362025,
  66e-6,
  0.344581,
  63e-6,
  0.327909,
  61e-6,
  0.311736,
  58e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999997,
  0,
  0.999995,
  0,
  0.999992,
  0,
  0.999985,
  0,
  0.999977,
  0,
  0.999966,
  0,
  0.999948,
  0,
  0.999923,
  1e-6,
  0.999884,
  2e-6,
  0.999826,
  4e-6,
  0.999732,
  8e-6,
  0.999561,
  14e-6,
  0.999191,
  26e-6,
  0.997955,
  41e-6,
  0.992228,
  28e-6,
  0.987638,
  21e-6,
  0.983395,
  22e-6,
  0.978614,
  27e-6,
  0.972389,
  37e-6,
  0.964392,
  47e-6,
  0.95861,
  51e-6,
  0.952806,
  49e-6,
  0.94712,
  57e-6,
  0.940104,
  67e-6,
  0.930398,
  69e-6,
  0.919866,
  74e-6,
  0.907853,
  81e-6,
  0.894078,
  83e-6,
  0.881177,
  89e-6,
  0.867575,
  94e-6,
  0.852107,
  97e-6,
  0.835502,
  101e-6,
  0.81756,
  103e-6,
  0.79984,
  107e-6,
  0.780998,
  108e-6,
  0.761132,
  11e-5,
  0.740429,
  11e-5,
  0.719836,
  111e-6,
  0.698467,
  111e-6,
  0.676446,
  11e-5,
  0.654635,
  11e-5,
  0.632411,
  109e-6,
  0.609986,
  107e-6,
  0.587872,
  105e-6,
  0.565528,
  103e-6,
  0.543563,
  101e-6,
  0.52176,
  98e-6,
  0.500188,
  95e-6,
  0.479204,
  92e-6,
  0.458413,
  89e-6,
  0.438314,
  86e-6,
  0.418573,
  82e-6,
  0.39947,
  79e-6,
  0.380892,
  76e-6,
  0.362953,
  73e-6,
  0.345601,
  7e-5,
  0.328895,
  66e-6,
  0.312808,
  63e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999995,
  0,
  0.999989,
  0,
  0.999983,
  0,
  0.999974,
  0,
  0.999959,
  0,
  0.999939,
  1e-6,
  0.999911,
  1e-6,
  0.999868,
  3e-6,
  0.999804,
  5e-6,
  0.9997,
  1e-5,
  0.99951,
  19e-6,
  0.999078,
  32e-6,
  0.997428,
  47e-6,
  0.99162,
  29e-6,
  0.987479,
  23e-6,
  0.983582,
  26e-6,
  0.979186,
  34e-6,
  0.97325,
  45e-6,
  0.965221,
  57e-6,
  0.957262,
  54e-6,
  0.952211,
  59e-6,
  0.946631,
  69e-6,
  0.939391,
  79e-6,
  0.929795,
  79e-6,
  0.91965,
  88e-6,
  0.907737,
  95e-6,
  0.893899,
  97e-6,
  0.880239,
  105e-6,
  0.866562,
  108e-6,
  0.85164,
  113e-6,
  0.835021,
  117e-6,
  0.817311,
  12e-5,
  0.798845,
  122e-6,
  0.780479,
  125e-6,
  0.760694,
  125e-6,
  0.740142,
  127e-6,
  0.719248,
  126e-6,
  0.698209,
  127e-6,
  0.676398,
  126e-6,
  0.654378,
  124e-6,
  0.632484,
  123e-6,
  0.610113,
  121e-6,
  0.587931,
  118e-6,
  0.565872,
  116e-6,
  0.543814,
  113e-6,
  0.522265,
  11e-5,
  0.500835,
  106e-6,
  0.479818,
  103e-6,
  0.459258,
  99e-6,
  0.439061,
  95e-6,
  0.419552,
  92e-6,
  0.400399,
  88e-6,
  0.381976,
  84e-6,
  0.364009,
  81e-6,
  0.346761,
  77e-6,
  0.330049,
  74e-6,
  0.314018,
  7e-5,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999997,
  0,
  0.999992,
  0,
  0.999989,
  0,
  0.99998,
  0,
  0.999969,
  0,
  0.999953,
  1e-6,
  0.999929,
  1e-6,
  0.999898,
  2e-6,
  0.999849,
  4e-6,
  0.999778,
  7e-6,
  0.999661,
  13e-6,
  0.999451,
  24e-6,
  0.998936,
  4e-5,
  0.99662,
  52e-6,
  0.991094,
  3e-5,
  0.987487,
  28e-6,
  0.983731,
  32e-6,
  0.979647,
  42e-6,
  0.973837,
  56e-6,
  0.96584,
  68e-6,
  0.956309,
  62e-6,
  0.951523,
  7e-5,
  0.946003,
  84e-6,
  0.938454,
  91e-6,
  0.929279,
  94e-6,
  0.919239,
  104e-6,
  0.907293,
  11e-5,
  0.893936,
  115e-6,
  0.879674,
  122e-6,
  0.865668,
  126e-6,
  0.850998,
  132e-6,
  0.834498,
  135e-6,
  0.816903,
  139e-6,
  0.798235,
  141e-6,
  0.779724,
  144e-6,
  0.760251,
  145e-6,
  0.739808,
  145e-6,
  0.718762,
  145e-6,
  0.697815,
  144e-6,
  0.67631,
  144e-6,
  0.654278,
  142e-6,
  0.632347,
  139e-6,
  0.610296,
  137e-6,
  0.588039,
  134e-6,
  0.566218,
  131e-6,
  0.544346,
  127e-6,
  0.522701,
  123e-6,
  0.501542,
  119e-6,
  0.480508,
  115e-6,
  0.460092,
  111e-6,
  0.440021,
  107e-6,
  0.420446,
  102e-6,
  0.401512,
  98e-6,
  0.38299,
  94e-6,
  0.365232,
  9e-5,
  0.347865,
  85e-6,
  0.331342,
  82e-6,
  0.315202,
  77e-6,
  1,
  0,
  1,
  0,
  1,
  0,
  1,
  0,
  0.999999,
  0,
  0.999998,
  0,
  0.999995,
  0,
  0.999992,
  0,
  0.999986,
  0,
  0.999976,
  1e-6,
  0.999964,
  1e-6,
  0.999945,
  1e-6,
  0.999919,
  2e-6,
  0.999882,
  3e-6,
  0.999829,
  5e-6,
  0.999749,
  1e-5,
  0.99962,
  18e-6,
  0.999382,
  31e-6,
  0.998751,
  5e-5,
  0.995344,
  51e-6,
  0.990768,
  35e-6,
  0.987464,
  34e-6,
  0.983846,
  4e-5,
  0.980007,
  53e-6,
  0.974494,
  7e-5,
  0.96622,
  78e-6,
  0.956273,
  75e-6,
  0.950952,
  86e-6,
  0.945215,
  1e-4,
  0.937287,
  104e-6,
  0.928649,
  112e-6,
  0.918791,
  124e-6,
  0.906685,
  127e-6,
  0.893706,
  136e-6,
  0.879248,
  142e-6,
  0.864685,
  148e-6,
  0.850032,
  154e-6,
  0.833853,
  157e-6,
  0.816353,
  161e-6,
  0.797834,
  164e-6,
  0.778831,
  165e-6,
  0.759756,
  167e-6,
  0.739419,
  167e-6,
  0.718491,
  167e-6,
  0.697392,
  166e-6,
  0.676102,
  164e-6,
  0.654243,
  162e-6,
  0.632176,
  159e-6,
  0.610407,
  155e-6,
  0.588394,
  152e-6,
  0.56645,
  148e-6,
  0.5449,
  144e-6,
  0.523276,
  139e-6,
  0.502179,
  134e-6,
  0.481359,
  129e-6,
  0.46092,
  125e-6,
  0.441084,
  12e-5,
  0.421517,
  115e-6,
  0.402721,
  11e-5,
  0.384222,
  105e-6,
  0.366534,
  1e-4,
  0.349205,
  95e-6,
  0.332702,
  91e-6,
  0.316599,
  86e-6,
  1,
  1e-6,
  1,
  1e-6,
  1,
  1e-6,
  0.999999,
  1e-6,
  0.999999,
  1e-6,
  0.999998,
  1e-6,
  0.999995,
  1e-6,
  0.99999,
  1e-6,
  0.999984,
  1e-6,
  0.999973,
  1e-6,
  0.999959,
  1e-6,
  0.999936,
  2e-6,
  0.999907,
  3e-6,
  0.999866,
  4e-6,
  0.999806,
  8e-6,
  0.999716,
  13e-6,
  0.999576,
  23e-6,
  0.9993,
  39e-6,
  0.998498,
  61e-6,
  0.994132,
  49e-6,
  0.99031,
  38e-6,
  0.987409,
  42e-6,
  0.983981,
  5e-5,
  0.980268,
  67e-6,
  0.974875,
  85e-6,
  0.966063,
  86e-6,
  0.956779,
  9e-5,
  0.950259,
  106e-6,
  0.944239,
  119e-6,
  0.936341,
  122e-6,
  0.928047,
  135e-6,
  0.918065,
  146e-6,
  0.906267,
  151e-6,
  0.893419,
  162e-6,
  0.878758,
  166e-6,
  0.863699,
  174e-6,
  0.848876,
  178e-6,
  0.833032,
  184e-6,
  0.815557,
  186e-6,
  0.797323,
  191e-6,
  0.778124,
  192e-6,
  0.758929,
  193e-6,
  0.738979,
  193e-6,
  0.718213,
  192e-6,
  0.696947,
  19e-5,
  0.675807,
  188e-6,
  0.654147,
  184e-6,
  0.63229,
  181e-6,
  0.610499,
  177e-6,
  0.588747,
  173e-6,
  0.566783,
  167e-6,
  0.545359,
  163e-6,
  0.523984,
  157e-6,
  0.502917,
  152e-6,
  0.482294,
  146e-6,
  0.461945,
  14e-5,
  0.442133,
  134e-6,
  0.422705,
  128e-6,
  0.403916,
  123e-6,
  0.38554,
  117e-6,
  0.367909,
  112e-6,
  0.350651,
  106e-6,
  0.334208,
  101e-6,
  0.318123,
  96e-6,
  1,
  1e-6,
  1,
  1e-6,
  1,
  1e-6,
  1,
  1e-6,
  0.999999,
  1e-6,
  0.999997,
  1e-6,
  0.999995,
  1e-6,
  0.999989,
  1e-6,
  0.999981,
  1e-6,
  0.999969,
  2e-6,
  0.999952,
  2e-6,
  0.999928,
  3e-6,
  0.999895,
  4e-6,
  0.999848,
  7e-6,
  0.999781,
  11e-6,
  0.999682,
  18e-6,
  0.999523,
  31e-6,
  0.999205,
  5e-5,
  0.998131,
  73e-6,
  0.993334,
  51e-6,
  0.99016,
  47e-6,
  0.987321,
  52e-6,
  0.984099,
  64e-6,
  0.980432,
  84e-6,
  0.974976,
  103e-6,
  0.966429,
  1e-4,
  0.957633,
  111e-6,
  0.949422,
  129e-6,
  0.943045,
  14e-5,
  0.935448,
  146e-6,
  0.927225,
  162e-6,
  0.917033,
  169e-6,
  0.905762,
  18e-5,
  0.892879,
  19e-5,
  0.878435,
  196e-6,
  0.863114,
  205e-6,
  0.84776,
  209e-6,
  0.832084,
  215e-6,
  0.814915,
  218e-6,
  0.796711,
  22e-5,
  0.777603,
  223e-6,
  0.757991,
  222e-6,
  0.738371,
  223e-6,
  0.717872,
  221e-6,
  0.696619,
  218e-6,
  0.675379,
  216e-6,
  0.65411,
  212e-6,
  0.63241,
  207e-6,
  0.61046,
  202e-6,
  0.58903,
  197e-6,
  0.567267,
  19e-5,
  0.545886,
  185e-6,
  0.524714,
  177e-6,
  0.503789,
  171e-6,
  0.483204,
  165e-6,
  0.462976,
  157e-6,
  0.443294,
  151e-6,
  0.423988,
  144e-6,
  0.405325,
  138e-6,
  0.386981,
  131e-6,
  0.369436,
  125e-6,
  0.35219,
  118e-6,
  0.335804,
  113e-6,
  0.319749,
  107e-6,
  1,
  2e-6,
  1,
  2e-6,
  1,
  2e-6,
  0.999999,
  2e-6,
  0.999999,
  2e-6,
  0.999997,
  2e-6,
  0.999993,
  2e-6,
  0.999987,
  2e-6,
  0.999979,
  3e-6,
  0.999965,
  3e-6,
  0.999947,
  3e-6,
  0.999918,
  5e-6,
  0.999881,
  6e-6,
  0.999828,
  1e-5,
  0.999753,
  15e-6,
  0.999642,
  25e-6,
  0.999464,
  4e-5,
  0.999089,
  64e-6,
  0.997567,
  86e-6,
  0.992903,
  59e-6,
  0.990011,
  58e-6,
  0.987192,
  65e-6,
  0.98418,
  82e-6,
  0.980491,
  106e-6,
  0.974779,
  122e-6,
  0.96675,
  119e-6,
  0.958248,
  136e-6,
  0.948884,
  155e-6,
  0.941673,
  162e-6,
  0.934521,
  177e-6,
  0.926205,
  193e-6,
  0.916089,
  2e-4,
  0.904963,
  214e-6,
  0.892089,
  222e-6,
  0.878028,
  233e-6,
  0.86249,
  239e-6,
  0.846587,
  247e-6,
  0.830988,
  251e-6,
  0.814165,
  256e-6,
  0.796135,
  258e-6,
  0.777052,
  259e-6,
  0.757201,
  258e-6,
  0.737655,
  257e-6,
  0.717477,
  255e-6,
  0.696433,
  252e-6,
  0.675084,
  247e-6,
  0.653907,
  242e-6,
  0.632561,
  237e-6,
  0.610658,
  229e-6,
  0.589322,
  224e-6,
  0.567857,
  216e-6,
  0.54652,
  209e-6,
  0.525433,
  202e-6,
  0.504679,
  193e-6,
  0.484203,
  186e-6,
  0.464203,
  178e-6,
  0.444549,
  17e-5,
  0.425346,
  162e-6,
  0.406706,
  154e-6,
  0.388576,
  147e-6,
  0.37094,
  139e-6,
  0.353996,
  133e-6,
  0.337391,
  126e-6,
  0.321648,
  12e-5,
  1,
  4e-6,
  1,
  4e-6,
  1,
  4e-6,
  0.999999,
  4e-6,
  0.999998,
  4e-6,
  0.999996,
  4e-6,
  0.999992,
  4e-6,
  0.999986,
  4e-6,
  0.999976,
  4e-6,
  0.999961,
  5e-6,
  0.999938,
  6e-6,
  0.999908,
  7e-6,
  0.999865,
  1e-5,
  0.999807,
  14e-6,
  0.999723,
  22e-6,
  0.999602,
  34e-6,
  0.999398,
  53e-6,
  0.998946,
  81e-6,
  0.996647,
  94e-6,
  0.992298,
  67e-6,
  0.989802,
  72e-6,
  0.987019,
  82e-6,
  0.984219,
  105e-6,
  0.980425,
  131e-6,
  0.974241,
  14e-5,
  0.967006,
  146e-6,
  0.95893,
  167e-6,
  0.949157,
  188e-6,
  0.94062,
  195e-6,
  0.933509,
  214e-6,
  0.925088,
  23e-5,
  0.915178,
  24e-5,
  0.904093,
  255e-6,
  0.891337,
  264e-6,
  0.877326,
  275e-6,
  0.861794,
  281e-6,
  0.845758,
  29e-5,
  0.829792,
  294e-6,
  0.813037,
  297e-6,
  0.795285,
  3e-4,
  0.776323,
  3e-4,
  0.756673,
  3e-4,
  0.736856,
  298e-6,
  0.716883,
  294e-6,
  0.696089,
  289e-6,
  0.67505,
  285e-6,
  0.653509,
  277e-6,
  0.63258,
  272e-6,
  0.61104,
  263e-6,
  0.589567,
  255e-6,
  0.568322,
  246e-6,
  0.547235,
  237e-6,
  0.52616,
  228e-6,
  0.505716,
  219e-6,
  0.485274,
  21e-5,
  0.465411,
  201e-6,
  0.445854,
  191e-6,
  0.426911,
  183e-6,
  0.408222,
  174e-6,
  0.390307,
  165e-6,
  0.372624,
  157e-6,
  0.355804,
  149e-6,
  0.33924,
  141e-6,
  0.323534,
  134e-6,
  1,
  6e-6,
  1,
  6e-6,
  1,
  6e-6,
  0.999999,
  6e-6,
  0.999998,
  6e-6,
  0.999996,
  6e-6,
  0.999991,
  7e-6,
  0.999984,
  7e-6,
  0.999973,
  7e-6,
  0.999955,
  8e-6,
  0.999931,
  9e-6,
  0.999896,
  11e-6,
  0.999847,
  15e-6,
  0.999784,
  21e-6,
  0.999692,
  3e-5,
  0.999554,
  45e-6,
  0.999326,
  69e-6,
  0.998757,
  102e-6,
  0.995367,
  96e-6,
  0.99209,
  83e-6,
  0.989517,
  89e-6,
  0.987008,
  106e-6,
  0.98421,
  133e-6,
  0.98021,
  162e-6,
  0.973676,
  162e-6,
  0.967052,
  179e-6,
  0.959385,
  207e-6,
  0.949461,
  225e-6,
  0.939578,
  236e-6,
  0.932416,
  259e-6,
  0.923759,
  271e-6,
  0.914223,
  289e-6,
  0.902942,
  301e-6,
  0.890419,
  314e-6,
  0.876639,
  324e-6,
  0.861316,
  332e-6,
  0.84496,
  338e-6,
  0.828427,
  346e-6,
  0.811871,
  348e-6,
  0.794397,
  35e-5,
  0.775726,
  35e-5,
  0.75617,
  347e-6,
  0.736091,
  344e-6,
  0.716213,
  341e-6,
  0.695736,
  332e-6,
  0.674961,
  328e-6,
  0.653518,
  319e-6,
  0.632574,
  31e-5,
  0.61134,
  301e-6,
  0.590017,
  291e-6,
  0.568752,
  28e-5,
  0.548061,
  27e-5,
  0.52711,
  259e-6,
  0.506682,
  248e-6,
  0.486524,
  237e-6,
  0.466812,
  227e-6,
  0.44732,
  216e-6,
  0.428473,
  206e-6,
  0.409921,
  196e-6,
  0.392028,
  185e-6,
  0.374606,
  176e-6,
  0.357601,
  167e-6,
  0.341348,
  158e-6,
  0.32542,
  149e-6,
  1,
  1e-5,
  1,
  1e-5,
  1,
  1e-5,
  0.999999,
  1e-5,
  0.999998,
  1e-5,
  0.999995,
  11e-6,
  0.999991,
  11e-6,
  0.999982,
  11e-6,
  0.999968,
  12e-6,
  0.99995,
  13e-6,
  0.999922,
  15e-6,
  0.999884,
  18e-6,
  0.99983,
  22e-6,
  0.999758,
  3e-5,
  0.999654,
  42e-6,
  0.999503,
  61e-6,
  0.999237,
  9e-5,
  0.998491,
  127e-6,
  0.994594,
  108e-6,
  0.99178,
  103e-6,
  0.989265,
  112e-6,
  0.986998,
  136e-6,
  0.984137,
  169e-6,
  0.979798,
  197e-6,
  0.97337,
  197e-6,
  0.967239,
  223e-6,
  0.959543,
  254e-6,
  0.949466,
  266e-6,
  0.939074,
  288e-6,
  0.931118,
  311e-6,
  0.922525,
  326e-6,
  0.912983,
  346e-6,
  0.901617,
  356e-6,
  0.889487,
  374e-6,
  0.875787,
  383e-6,
  0.860654,
  394e-6,
  0.844417,
  4e-4,
  0.82741,
  405e-6,
  0.810545,
  407e-6,
  0.793312,
  407e-6,
  0.774847,
  407e-6,
  0.755621,
  405e-6,
  0.735511,
  397e-6,
  0.715435,
  394e-6,
  0.695403,
  385e-6,
  0.674681,
  376e-6,
  0.65359,
  366e-6,
  0.632471,
  355e-6,
  0.61151,
  344e-6,
  0.59064,
  332e-6,
  0.569386,
  319e-6,
  0.548785,
  307e-6,
  0.528146,
  294e-6,
  0.507872,
  282e-6,
  0.487805,
  269e-6,
  0.468196,
  256e-6,
  0.448922,
  244e-6,
  0.430093,
  232e-6,
  0.411845,
  22e-5,
  0.393808,
  209e-6,
  0.376615,
  198e-6,
  0.359655,
  187e-6,
  0.343452,
  177e-6,
  0.32765,
  168e-6,
  1,
  17e-6,
  1,
  17e-6,
  1,
  17e-6,
  0.999999,
  17e-6,
  0.999998,
  17e-6,
  0.999995,
  17e-6,
  0.99999,
  18e-6,
  0.999979,
  18e-6,
  0.999966,
  19e-6,
  0.999944,
  21e-6,
  0.999912,
  23e-6,
  0.999869,
  27e-6,
  0.999811,
  33e-6,
  0.99973,
  43e-6,
  0.999617,
  59e-6,
  0.999445,
  83e-6,
  0.999138,
  118e-6,
  0.998095,
  157e-6,
  0.993919,
  125e-6,
  0.991333,
  126e-6,
  0.989226,
  145e-6,
  0.986954,
  176e-6,
  0.983982,
  214e-6,
  0.979128,
  235e-6,
  0.973327,
  244e-6,
  0.967416,
  277e-6,
  0.959729,
  309e-6,
  0.949758,
  322e-6,
  0.939173,
  35e-5,
  0.9296,
  37e-5,
  0.921181,
  391e-6,
  0.91164,
  414e-6,
  0.900435,
  427e-6,
  0.888183,
  441e-6,
  0.874772,
  455e-6,
  0.859566,
  462e-6,
  0.843579,
  472e-6,
  0.826453,
  474e-6,
  0.809164,
  477e-6,
  0.792179,
  478e-6,
  0.773866,
  473e-6,
  0.754944,
  47e-5,
  0.735133,
  462e-6,
  0.714858,
  454e-6,
  0.694829,
  444e-6,
  0.674453,
  432e-6,
  0.653685,
  42e-5,
  0.632666,
  407e-6,
  0.611676,
  392e-6,
  0.591193,
  379e-6,
  0.570145,
  363e-6,
  0.549566,
  349e-6,
  0.529278,
  334e-6,
  0.509026,
  318e-6,
  0.489186,
  304e-6,
  0.469662,
  289e-6,
  0.450691,
  275e-6,
  0.431841,
  261e-6,
  0.413752,
  248e-6,
  0.395951,
  235e-6,
  0.378633,
  222e-6,
  0.36194,
  211e-6,
  0.345599,
  198e-6,
  0.329999,
  188e-6,
  1,
  27e-6,
  1,
  27e-6,
  1,
  27e-6,
  0.999999,
  27e-6,
  0.999998,
  27e-6,
  0.999994,
  27e-6,
  0.999988,
  28e-6,
  0.999977,
  29e-6,
  0.999961,
  3e-5,
  0.999937,
  32e-6,
  0.999904,
  36e-6,
  0.999854,
  41e-6,
  0.99979,
  49e-6,
  0.999699,
  62e-6,
  0.999572,
  82e-6,
  0.999381,
  112e-6,
  0.999016,
  154e-6,
  0.997437,
  188e-6,
  0.993545,
  156e-6,
  0.991135,
  161e-6,
  0.989157,
  188e-6,
  0.986874,
  226e-6,
  0.983714,
  269e-6,
  0.978301,
  277e-6,
  0.973227,
  303e-6,
  0.967317,
  342e-6,
  0.959477,
  371e-6,
  0.950012,
  393e-6,
  0.939484,
  428e-6,
  0.928135,
  444e-6,
  0.919819,
  473e-6,
  0.910049,
  492e-6,
  0.899181,
  513e-6,
  0.886881,
  524e-6,
  0.87359,
  54e-5,
  0.858613,
  547e-6,
  0.842809,
  555e-6,
  0.825727,
  558e-6,
  0.808086,
  558e-6,
  0.790728,
  556e-6,
  0.772987,
  553e-6,
  0.7541,
  544e-6,
  0.734669,
  536e-6,
  0.714411,
  523e-6,
  0.694196,
  512e-6,
  0.674252,
  497e-6,
  0.65357,
  481e-6,
  0.632999,
  467e-6,
  0.611994,
  449e-6,
  0.591604,
  432e-6,
  0.571134,
  415e-6,
  0.550528,
  396e-6,
  0.530292,
  379e-6,
  0.510364,
  361e-6,
  0.490749,
  344e-6,
  0.471266,
  328e-6,
  0.452462,
  311e-6,
  0.433907,
  295e-6,
  0.415659,
  279e-6,
  0.398138,
  265e-6,
  0.380833,
  25e-5,
  0.364247,
  236e-6,
  0.348041,
  223e-6,
  0.332389,
  211e-6,
  1,
  42e-6,
  1,
  42e-6,
  1,
  42e-6,
  0.999999,
  42e-6,
  0.999997,
  42e-6,
  0.999993,
  43e-6,
  0.999986,
  43e-6,
  0.999974,
  44e-6,
  0.999956,
  46e-6,
  0.99993,
  49e-6,
  0.999892,
  54e-6,
  0.999838,
  61e-6,
  0.999767,
  72e-6,
  0.999666,
  88e-6,
  0.999525,
  113e-6,
  0.999311,
  15e-5,
  0.998865,
  2e-4,
  0.996278,
  211e-6,
  0.992956,
  19e-5,
  0.991017,
  21e-5,
  0.989055,
  244e-6,
  0.986741,
  29e-5,
  0.983288,
  334e-6,
  0.977784,
  34e-5,
  0.973037,
  378e-6,
  0.967181,
  424e-6,
  0.958971,
  444e-6,
  0.950093,
  483e-6,
  0.939552,
  518e-6,
  0.927678,
  539e-6,
  0.918278,
  569e-6,
  0.908449,
  589e-6,
  0.897713,
  612e-6,
  0.885533,
  626e-6,
  0.872131,
  639e-6,
  0.857517,
  647e-6,
  0.841796,
  652e-6,
  0.824726,
  654e-6,
  0.807297,
  656e-6,
  0.789058,
  647e-6,
  0.77189,
  644e-6,
  0.753082,
  63e-5,
  0.7341,
  622e-6,
  0.714094,
  605e-6,
  0.693839,
  589e-6,
  0.673891,
  573e-6,
  0.653565,
  553e-6,
  0.633326,
  533e-6,
  0.612582,
  515e-6,
  0.59205,
  493e-6,
  0.571918,
  472e-6,
  0.551572,
  452e-6,
  0.531553,
  43e-5,
  0.51175,
  41e-5,
  0.49238,
  39e-5,
  0.473143,
  37e-5,
  0.45423,
  351e-6,
  0.435963,
  332e-6,
  0.41787,
  315e-6,
  0.400387,
  297e-6,
  0.383332,
  281e-6,
  0.366665,
  265e-6,
  0.350633,
  251e-6,
  0.334964,
  236e-6,
  1,
  64e-6,
  1,
  64e-6,
  1,
  64e-6,
  0.999999,
  64e-6,
  0.999997,
  65e-6,
  0.999994,
  65e-6,
  0.999985,
  66e-6,
  0.999972,
  68e-6,
  0.999952,
  7e-5,
  0.999922,
  74e-6,
  0.99988,
  8e-5,
  0.99982,
  9e-5,
  0.999741,
  104e-6,
  0.999629,
  125e-6,
  0.999474,
  156e-6,
  0.999229,
  201e-6,
  0.998662,
  259e-6,
  0.995299,
  245e-6,
  0.992732,
  245e-6,
  0.990847,
  273e-6,
  0.988911,
  316e-6,
  0.98654,
  372e-6,
  0.982636,
  41e-5,
  0.977346,
  422e-6,
  0.972909,
  476e-6,
  0.966821,
  522e-6,
  0.958686,
  545e-6,
  0.949754,
  589e-6,
  0.939184,
  62e-5,
  0.927505,
  654e-6,
  0.916606,
  682e-6,
  0.906707,
  704e-6,
  0.895937,
  726e-6,
  0.883913,
  744e-6,
  0.870642,
  755e-6,
  0.856241,
  764e-6,
  0.84069,
  771e-6,
  0.823728,
  766e-6,
  0.806481,
  768e-6,
  0.787924,
  754e-6,
  0.770588,
  75e-5,
  0.751991,
  732e-6,
  0.733407,
  718e-6,
  0.713688,
  701e-6,
  0.693595,
  679e-6,
  0.673426,
  657e-6,
  0.65359,
  636e-6,
  0.633576,
  612e-6,
  0.613144,
  586e-6,
  0.592711,
  563e-6,
  0.572722,
  538e-6,
  0.552762,
  513e-6,
  0.532985,
  49e-5,
  0.513219,
  464e-6,
  0.493992,
  442e-6,
  0.47509,
  419e-6,
  0.456287,
  397e-6,
  0.438152,
  376e-6,
  0.420294,
  355e-6,
  0.402749,
  335e-6,
  0.385879,
  316e-6,
  0.369352,
  298e-6,
  0.353301,
  281e-6,
  0.337781,
  265e-6,
  1,
  97e-6,
  1,
  97e-6,
  1,
  97e-6,
  0.999999,
  97e-6,
  0.999997,
  97e-6,
  0.999993,
  98e-6,
  0.999984,
  99e-6,
  0.999969,
  101e-6,
  0.999946,
  105e-6,
  0.999913,
  11e-5,
  0.999868,
  118e-6,
  0.999801,
  13e-5,
  0.999712,
  149e-6,
  0.999589,
  175e-6,
  0.999416,
  214e-6,
  0.999136,
  269e-6,
  0.998367,
  333e-6,
  0.994701,
  305e-6,
  0.992497,
  318e-6,
  0.990608,
  354e-6,
  0.988715,
  409e-6,
  0.986241,
  473e-6,
  0.981696,
  495e-6,
  0.977097,
  533e-6,
  0.972583,
  594e-6,
  0.966142,
  637e-6,
  0.95823,
  67e-5,
  0.949677,
  719e-6,
  0.939226,
  751e-6,
  0.927501,
  793e-6,
  0.915199,
  82e-5,
  0.90498,
  848e-6,
  0.894243,
  869e-6,
  0.882154,
  884e-6,
  0.869161,
  898e-6,
  0.854751,
  901e-6,
  0.839368,
  907e-6,
  0.822874,
  902e-6,
  0.805514,
  897e-6,
  0.78716,
  882e-6,
  0.769061,
  87e-5,
  0.751,
  852e-6,
  0.732614,
  831e-6,
  0.713171,
  807e-6,
  0.693472,
  783e-6,
  0.673528,
  756e-6,
  0.653397,
  727e-6,
  0.633781,
  7e-4,
  0.613877,
  671e-6,
  0.593506,
  64e-5,
  0.573667,
  614e-6,
  0.553932,
  583e-6,
  0.534345,
  554e-6,
  0.515042,
  528e-6,
  0.495674,
  499e-6,
  0.477132,
  474e-6,
  0.458609,
  448e-6,
  0.440354,
  424e-6,
  0.422765,
  4e-4,
  0.405472,
  378e-6,
  0.388482,
  355e-6,
  0.372191,
  336e-6,
  0.356099,
  315e-6,
  0.340737,
  298e-6,
  1,
  143e-6,
  1,
  143e-6,
  1,
  143e-6,
  0.999999,
  144e-6,
  0.999996,
  144e-6,
  0.999991,
  145e-6,
  0.999981,
  147e-6,
  0.999966,
  149e-6,
  0.999941,
  154e-6,
  0.999905,
  161e-6,
  0.999852,
  172e-6,
  0.99978,
  187e-6,
  0.999681,
  21e-5,
  0.999546,
  244e-6,
  0.999352,
  292e-6,
  0.999027,
  357e-6,
  0.997886,
  422e-6,
  0.99419,
  385e-6,
  0.99214,
  41e-5,
  0.990274,
  456e-6,
  0.988455,
  527e-6,
  0.985804,
  598e-6,
  0.98103,
  613e-6,
  0.976674,
  668e-6,
  0.972021,
  737e-6,
  0.965274,
  774e-6,
  0.958046,
  831e-6,
  0.949333,
  876e-6,
  0.939135,
  917e-6,
  0.927119,
  952e-6,
  0.91469,
  991e-6,
  0.903006,
  1013e-6,
  0.892368,
  1038e-6,
  0.880231,
  105e-5,
  0.867432,
  1063e-6,
  0.853208,
  1068e-6,
  0.837956,
  1065e-6,
  0.821772,
  1059e-6,
  0.804328,
  1047e-6,
  0.786465,
  1032e-6,
  0.768004,
  1011e-6,
  0.74972,
  986e-6,
  0.731682,
  963e-6,
  0.712813,
  932e-6,
  0.693139,
  899e-6,
  0.673566,
  87e-5,
  0.653483,
  836e-6,
  0.633891,
  8e-4,
  0.614433,
  767e-6,
  0.594586,
  732e-6,
  0.574769,
  696e-6,
  0.555149,
  664e-6,
  0.535898,
  63e-5,
  0.516753,
  596e-6,
  0.497816,
  567e-6,
  0.479034,
  534e-6,
  0.460975,
  507e-6,
  0.442935,
  477e-6,
  0.425263,
  451e-6,
  0.408248,
  425e-6,
  0.391339,
  4e-4,
  0.37513,
  378e-6,
  0.359172,
  354e-6,
  0.343876,
  335e-6,
  1,
  209e-6,
  1,
  209e-6,
  1,
  209e-6,
  0.999999,
  209e-6,
  0.999996,
  21e-5,
  0.999991,
  211e-6,
  0.999979,
  213e-6,
  0.999963,
  217e-6,
  0.999933,
  223e-6,
  0.999894,
  232e-6,
  0.999837,
  246e-6,
  0.999756,
  266e-6,
  0.999648,
  295e-6,
  0.999499,
  337e-6,
  0.999283,
  396e-6,
  0.998896,
  474e-6,
  0.997006,
  52e-5,
  0.993819,
  497e-6,
  0.991632,
  524e-6,
  0.989875,
  587e-6,
  0.988109,
  676e-6,
  0.985155,
  748e-6,
  0.980479,
  769e-6,
  0.976271,
  841e-6,
  0.971347,
  911e-6,
  0.964528,
  953e-6,
  0.957632,
  1022e-6,
  0.948681,
  1061e-6,
  0.938716,
  1119e-6,
  0.926629,
  1148e-6,
  0.914025,
  119e-5,
  0.901026,
  1212e-6,
  0.890358,
  1239e-6,
  0.878283,
  1253e-6,
  0.865459,
  1255e-6,
  0.851407,
  1261e-6,
  0.836276,
  1248e-6,
  0.820436,
  1244e-6,
  0.803253,
  1221e-6,
  0.785562,
  1201e-6,
  0.76718,
  1178e-6,
  0.748551,
  1143e-6,
  0.730564,
  1109e-6,
  0.712253,
  1076e-6,
  0.692867,
  1036e-6,
  0.673695,
  997e-6,
  0.653912,
  957e-6,
  0.634129,
  917e-6,
  0.615004,
  874e-6,
  0.595587,
  833e-6,
  0.575965,
  795e-6,
  0.5566,
  752e-6,
  0.537428,
  716e-6,
  0.518623,
  677e-6,
  0.499964,
  641e-6,
  0.481356,
  606e-6,
  0.463279,
  57e-5,
  0.445673,
  54e-5,
  0.428032,
  507e-6,
  0.411112,
  48e-5,
  0.394444,
  451e-6,
  0.378247,
  424e-6,
  0.362415,
  399e-6,
  0.347103,
  375e-6,
  1,
  301e-6,
  1,
  301e-6,
  1,
  301e-6,
  0.999998,
  301e-6,
  0.999996,
  302e-6,
  0.999989,
  303e-6,
  0.999977,
  306e-6,
  0.999958,
  311e-6,
  0.999927,
  319e-6,
  0.999884,
  331e-6,
  0.99982,
  348e-6,
  0.999733,
  374e-6,
  0.999613,
  41e-5,
  0.999447,
  462e-6,
  0.999204,
  533e-6,
  0.998725,
  625e-6,
  0.995871,
  632e-6,
  0.993194,
  632e-6,
  0.991541,
  689e-6,
  0.989773,
  767e-6,
  0.987647,
  864e-6,
  0.984193,
  922e-6,
  0.980016,
  971e-6,
  0.975859,
  106e-5,
  0.970514,
  1122e-6,
  0.963625,
  1172e-6,
  0.956959,
  1252e-6,
  0.947956,
  1294e-6,
  0.93809,
  1359e-6,
  0.92659,
  1393e-6,
  0.913829,
  1433e-6,
  0.90005,
  1458e-6,
  0.888129,
  1475e-6,
  0.87607,
  1488e-6,
  0.863461,
  1487e-6,
  0.849594,
  1489e-6,
  0.834531,
  1465e-6,
  0.81903,
  1458e-6,
  0.802122,
  143e-5,
  0.78445,
  1397e-6,
  0.766434,
  1363e-6,
  0.747816,
  1326e-6,
  0.729519,
  1283e-6,
  0.711454,
  1238e-6,
  0.692699,
  1191e-6,
  0.673723,
  1146e-6,
  0.654386,
  1096e-6,
  0.634673,
  1046e-6,
  0.615554,
  1e-3,
  0.596462,
  948e-6,
  0.577385,
  902e-6,
  0.558257,
  856e-6,
  0.5392,
  81e-5,
  0.520543,
  769e-6,
  0.502206,
  724e-6,
  0.48402,
  686e-6,
  0.465779,
  645e-6,
  0.448455,
  61e-5,
  0.431091,
  572e-6,
  0.414147,
  54e-5,
  0.39765,
  507e-6,
  0.381576,
  478e-6,
  0.365881,
  448e-6,
  0.350582,
  421e-6,
  1,
  427e-6,
  1,
  427e-6,
  1,
  427e-6,
  0.999998,
  428e-6,
  0.999995,
  429e-6,
  0.999988,
  431e-6,
  0.999976,
  434e-6,
  0.999952,
  441e-6,
  0.999919,
  451e-6,
  0.999871,
  466e-6,
  0.999801,
  488e-6,
  0.999704,
  52e-5,
  0.999572,
  566e-6,
  0.999389,
  629e-6,
  0.999114,
  715e-6,
  0.998488,
  819e-6,
  0.995234,
  804e-6,
  0.993021,
  83e-5,
  0.991407,
  903e-6,
  0.989625,
  997e-6,
  0.987064,
  1097e-6,
  0.983265,
  1144e-6,
  0.979535,
  1227e-6,
  0.975224,
  1326e-6,
  0.969574,
  1381e-6,
  0.963021,
  1459e-6,
  0.956046,
  1528e-6,
  0.947136,
  1582e-6,
  0.937313,
  1635e-6,
  0.926073,
  1684e-6,
  0.913121,
  1716e-6,
  0.899165,
  1742e-6,
  0.885891,
  1761e-6,
  0.873783,
  1764e-6,
  0.861331,
  1762e-6,
  0.847569,
  1753e-6,
  0.832785,
  1728e-6,
  0.817442,
  1702e-6,
  0.800613,
  1666e-6,
  0.783597,
  1629e-6,
  0.76571,
  1583e-6,
  0.747021,
  1531e-6,
  0.728593,
  148e-5,
  0.710661,
  1428e-6,
  0.692426,
  1369e-6,
  0.673623,
  1311e-6,
  0.65494,
  1256e-6,
  0.635448,
  1195e-6,
  0.616221,
  1138e-6,
  0.597531,
  1082e-6,
  0.578795,
  1027e-6,
  0.559892,
  971e-6,
  0.541307,
  92e-5,
  0.522608,
  868e-6,
  0.504484,
  821e-6,
  0.486603,
  773e-6,
  0.468802,
  73e-5,
  0.451172,
  685e-6,
  0.434348,
  648e-6,
  0.417445,
  606e-6,
  0.401077,
  572e-6,
  0.385039,
  536e-6,
  0.369483,
  504e-6,
  0.354272,
  473e-6,
  1,
  6e-4,
  1,
  6e-4,
  1,
  6e-4,
  0.999998,
  6e-4,
  0.999994,
  601e-6,
  0.999987,
  604e-6,
  0.999972,
  609e-6,
  0.999949,
  617e-6,
  0.999912,
  63e-5,
  0.999857,
  649e-6,
  0.999781,
  677e-6,
  0.999674,
  717e-6,
  0.999528,
  773e-6,
  0.999326,
  85e-5,
  0.999009,
  953e-6,
  0.998112,
  1064e-6,
  0.994496,
  1022e-6,
  0.992806,
  1086e-6,
  0.991211,
  1176e-6,
  0.989415,
  129e-5,
  0.986499,
  139e-5,
  0.982679,
  1445e-6,
  0.978839,
  154e-5,
  0.974295,
  1644e-6,
  0.968784,
  1715e-6,
  0.962324,
  1803e-6,
  0.954956,
  1864e-6,
  0.94624,
  1938e-6,
  0.936517,
  1982e-6,
  0.925186,
  203e-5,
  0.91252,
  2066e-6,
  0.898441,
  2078e-6,
  0.884394,
  2099e-6,
  0.871273,
  2087e-6,
  0.859057,
  2087e-6,
  0.845243,
  2055e-6,
  0.830723,
  2029e-6,
  0.815801,
  1995e-6,
  0.79914,
  1942e-6,
  0.782372,
  1888e-6,
  0.76482,
  1837e-6,
  0.746586,
  1774e-6,
  0.7281,
  1706e-6,
  0.709842,
  1641e-6,
  0.692019,
  1574e-6,
  0.67364,
  1503e-6,
  0.655277,
  1435e-6,
  0.636438,
  1364e-6,
  0.617364,
  1299e-6,
  0.598603,
  123e-5,
  0.580195,
  1166e-6,
  0.561786,
  1104e-6,
  0.543377,
  1041e-6,
  0.525093,
  984e-6,
  0.506791,
  927e-6,
  0.489291,
  874e-6,
  0.471811,
  822e-6,
  0.454435,
  775e-6,
  0.437493,
  727e-6,
  0.420977,
  684e-6,
  0.404729,
  644e-6,
  0.388756,
  603e-6,
  0.373344,
  568e-6,
  0.358191,
  532e-6,
  1,
  832e-6,
  1,
  832e-6,
  1,
  832e-6,
  0.999998,
  833e-6,
  0.999995,
  834e-6,
  0.999985,
  838e-6,
  0.999969,
  844e-6,
  0.999944,
  854e-6,
  0.999903,
  87e-5,
  0.999843,
  894e-6,
  0.999759,
  929e-6,
  0.999643,
  978e-6,
  0.99948,
  1047e-6,
  0.999255,
  114e-5,
  0.998885,
  1262e-6,
  0.997405,
  1359e-6,
  0.99424,
  1336e-6,
  0.992458,
  1409e-6,
  0.990929,
  1523e-6,
  0.989116,
  1659e-6,
  0.985624,
  1741e-6,
  0.982003,
  1821e-6,
  0.978336,
  1945e-6,
  0.973184,
  2027e-6,
  0.9678,
  2122e-6,
  0.961348,
  2214e-6,
  0.953841,
  2282e-6,
  0.94534,
  2357e-6,
  0.935552,
  2406e-6,
  0.924064,
  2444e-6,
  0.911827,
  2476e-6,
  0.897731,
  2484e-6,
  0.883409,
  2499e-6,
  0.868625,
  2467e-6,
  0.856529,
  2465e-6,
  0.842999,
  2424e-6,
  0.828505,
  2374e-6,
  0.813825,
  2326e-6,
  0.797813,
  2267e-6,
  0.781097,
  2197e-6,
  0.764038,
  2124e-6,
  0.746067,
  2048e-6,
  0.727687,
  1967e-6,
  0.709571,
  1888e-6,
  0.691503,
  1805e-6,
  0.673673,
  1718e-6,
  0.655732,
  1641e-6,
  0.637399,
  1559e-6,
  0.618616,
  1476e-6,
  0.60005,
  1401e-6,
  0.581713,
  1324e-6,
  0.563546,
  125e-5,
  0.545605,
  1182e-6,
  0.527559,
  1112e-6,
  0.509764,
  105e-5,
  0.49193,
  986e-6,
  0.475011,
  929e-6,
  0.457878,
  873e-6,
  0.440979,
  82e-5,
  0.424613,
  772e-6,
  0.408549,
  722e-6,
  0.392771,
  68e-5,
  0.377317,
  637e-6,
  0.362352,
  598e-6,
  1,
  1143e-6,
  1,
  1143e-6,
  0.999999,
  1143e-6,
  0.999998,
  1144e-6,
  0.999994,
  1146e-6,
  0.999984,
  115e-5,
  0.999967,
  1158e-6,
  0.999937,
  1171e-6,
  0.999894,
  1191e-6,
  0.999828,
  122e-5,
  0.999735,
  1263e-6,
  0.999606,
  1324e-6,
  0.999426,
  1407e-6,
  0.999173,
  1519e-6,
  0.99873,
  1661e-6,
  0.996243,
  1702e-6,
  0.993779,
  1728e-6,
  0.9919,
  1811e-6,
  0.990524,
  196e-5,
  0.98868,
  212e-5,
  0.984663,
  2176e-6,
  0.981457,
  2306e-6,
  0.977608,
  244e-5,
  0.972215,
  2513e-6,
  0.966798,
  2629e-6,
  0.960241,
  2714e-6,
  0.952489,
  2784e-6,
  0.944127,
  2854e-6,
  0.934282,
  291e-5,
  0.923271,
  2946e-6,
  0.910803,
  2963e-6,
  0.896705,
  2968e-6,
  0.88238,
  2966e-6,
  0.867116,
  2932e-6,
  0.853636,
  2894e-6,
  0.840469,
  2847e-6,
  0.82639,
  2786e-6,
  0.811759,
  2716e-6,
  0.796113,
  2632e-6,
  0.779518,
  2546e-6,
  0.763142,
  246e-5,
  0.745464,
  2365e-6,
  0.727491,
  2265e-6,
  0.709414,
  2164e-6,
  0.691396,
  2071e-6,
  0.67368,
  1971e-6,
  0.656049,
  187e-5,
  0.638188,
  1776e-6,
  0.620177,
  1685e-6,
  0.601506,
  1589e-6,
  0.58362,
  1506e-6,
  0.565496,
  1418e-6,
  0.54789,
  1337e-6,
  0.530323,
  126e-5,
  0.512795,
  1186e-6,
  0.495199,
  1115e-6,
  0.478101,
  1049e-6,
  0.461511,
  984e-6,
  0.444879,
  926e-6,
  0.428424,
  867e-6,
  0.412495,
  814e-6,
  0.396975,
  764e-6,
  0.381614,
  716e-6,
  0.366732,
  672e-6,
  1,
  1555e-6,
  1,
  1555e-6,
  1,
  1555e-6,
  0.999998,
  1556e-6,
  0.999994,
  1559e-6,
  0.999983,
  1564e-6,
  0.999963,
  1573e-6,
  0.999932,
  1589e-6,
  0.999882,
  1614e-6,
  0.99981,
  165e-5,
  0.999708,
  1703e-6,
  0.999565,
  1777e-6,
  0.999368,
  1877e-6,
  0.999081,
  201e-5,
  0.99852,
  2172e-6,
  0.99549,
  2174e-6,
  0.993252,
  2224e-6,
  0.991727,
  235e-5,
  0.989951,
  2506e-6,
  0.988029,
  2688e-6,
  0.984029,
  275e-5,
  0.980683,
  2898e-6,
  0.976554,
  3033e-6,
  0.97139,
  3133e-6,
  0.965544,
  3237e-6,
  0.95912,
  3334e-6,
  0.951183,
  3404e-6,
  0.942974,
  3475e-6,
  0.932642,
  3504e-6,
  0.922158,
  3545e-6,
  0.909404,
  3539e-6,
  0.896071,
  3544e-6,
  0.881206,
  3499e-6,
  0.866077,
  3473e-6,
  0.85093,
  3415e-6,
  0.837703,
  3334e-6,
  0.823878,
  3249e-6,
  0.809449,
  3163e-6,
  0.794379,
  3064e-6,
  0.778138,
  295e-5,
  0.761997,
  2841e-6,
  0.744938,
  2721e-6,
  0.727212,
  2607e-6,
  0.709549,
  2489e-6,
  0.691704,
  2368e-6,
  0.673689,
  2252e-6,
  0.656453,
  2138e-6,
  0.639128,
  2022e-6,
  0.621512,
  1914e-6,
  0.603598,
  181e-5,
  0.58559,
  1705e-6,
  0.567852,
  1609e-6,
  0.5503,
  1514e-6,
  0.533033,
  1425e-6,
  0.515942,
  134e-5,
  0.498814,
  126e-5,
  0.481595,
  1182e-6,
  0.465117,
  1112e-6,
  0.448865,
  1041e-6,
  0.432711,
  977e-6,
  0.416822,
  919e-6,
  0.401272,
  858e-6,
  0.386226,
  807e-6,
  0.371321,
  755e-6,
  1,
  2096e-6,
  1,
  2096e-6,
  1,
  2096e-6,
  0.999997,
  2097e-6,
  0.999991,
  21e-4,
  0.999979,
  2107e-6,
  0.999959,
  2118e-6,
  0.999925,
  2138e-6,
  0.99987,
  2168e-6,
  0.999791,
  2213e-6,
  0.999677,
  2277e-6,
  0.999521,
  2365e-6,
  0.999301,
  2485e-6,
  0.998977,
  2642e-6,
  0.998191,
  2817e-6,
  0.994801,
  2785e-6,
  0.993091,
  2888e-6,
  0.991571,
  3039e-6,
  0.9897,
  3216e-6,
  0.987023,
  3373e-6,
  0.983289,
  3461e-6,
  0.979892,
  3637e-6,
  0.975111,
  3736e-6,
  0.970351,
  3884e-6,
  0.964131,
  3971e-6,
  0.957747,
  4081e-6,
  0.949536,
  4135e-6,
  0.941372,
  4203e-6,
  0.931049,
  4228e-6,
  0.920647,
  425e-5,
  0.908033,
  4228e-6,
  0.895028,
  422e-5,
  0.879968,
  415e-5,
  0.864875,
  4088e-6,
  0.84918,
  4009e-6,
  0.834934,
  3912e-6,
  0.821397,
  3801e-6,
  0.807135,
  368e-5,
  0.792363,
  3552e-6,
  0.776661,
  3411e-6,
  0.760705,
  3281e-6,
  0.744408,
  314e-5,
  0.726994,
  2991e-6,
  0.709598,
  285e-5,
  0.692112,
  2712e-6,
  0.674435,
  2572e-6,
  0.65676,
  2434e-6,
  0.639982,
  2304e-6,
  0.622983,
  2178e-6,
  0.605471,
  205e-5,
  0.58796,
  1938e-6,
  0.570463,
  182e-5,
  0.553058,
  1715e-6,
  0.535894,
  1611e-6,
  0.519089,
  1514e-6,
  0.502454,
  1421e-6,
  0.485681,
  1335e-6,
  0.468935,
  125e-5,
  0.452951,
  1173e-6,
  0.437139,
  1102e-6,
  0.421446,
  1031e-6,
  0.405951,
  966e-6,
  0.391003,
  908e-6,
  0.376198,
  848e-6,
  1,
  2801e-6,
  1,
  2801e-6,
  0.999999,
  2801e-6,
  0.999997,
  2802e-6,
  0.999992,
  2806e-6,
  0.999979,
  2814e-6,
  0.999956,
  2828e-6,
  0.999916,
  2852e-6,
  0.999857,
  2889e-6,
  0.999768,
  2943e-6,
  0.999645,
  3019e-6,
  0.99947,
  3125e-6,
  0.999229,
  3267e-6,
  0.998852,
  345e-5,
  0.997558,
  3611e-6,
  0.994417,
  359e-5,
  0.992824,
  3724e-6,
  0.991344,
  3907e-6,
  0.989337,
  4104e-6,
  0.985811,
  421e-5,
  0.982772,
  4375e-6,
  0.979001,
  4551e-6,
  0.974102,
  4645e-6,
  0.969197,
  4806e-6,
  0.962759,
  4878e-6,
  0.956207,
  4982e-6,
  0.947909,
  5034e-6,
  0.939596,
  5075e-6,
  0.929642,
  5098e-6,
  0.918807,
  5085e-6,
  0.906921,
  5056e-6,
  0.893312,
  4988e-6,
  0.878933,
  4913e-6,
  0.863986,
  4826e-6,
  0.847936,
  4708e-6,
  0.832253,
  4569e-6,
  0.818619,
  4427e-6,
  0.804788,
  4277e-6,
  0.790241,
  4119e-6,
  0.775162,
  3948e-6,
  0.759463,
  3774e-6,
  0.743598,
  361e-5,
  0.72697,
  3436e-6,
  0.709646,
  3264e-6,
  0.69277,
  3097e-6,
  0.675371,
  2936e-6,
  0.657863,
  2777e-6,
  0.640772,
  2617e-6,
  0.624441,
  2474e-6,
  0.607497,
  2331e-6,
  0.590438,
  219e-5,
  0.573224,
  2066e-6,
  0.556168,
  1935e-6,
  0.539232,
  1825e-6,
  0.522352,
  1707e-6,
  0.506172,
  1606e-6,
  0.489842,
  1505e-6,
  0.473463,
  1409e-6,
  0.457266,
  1326e-6,
  0.441609,
  1238e-6,
  0.426348,
  1163e-6,
  0.411002,
  1089e-6,
  0.396045,
  1019e-6,
  0.381448,
  956e-6,
  1,
  3712e-6,
  1,
  3712e-6,
  1,
  3713e-6,
  0.999997,
  3714e-6,
  0.99999,
  3719e-6,
  0.999977,
  3728e-6,
  0.99995,
  3745e-6,
  0.999908,
  3774e-6,
  0.999843,
  3818e-6,
  0.999745,
  3883e-6,
  0.999608,
  3974e-6,
  0.999415,
  41e-4,
  0.999143,
  4267e-6,
  0.9987,
  4476e-6,
  0.996363,
  4553e-6,
  0.994021,
  4611e-6,
  0.992372,
  4764e-6,
  0.991007,
  4991e-6,
  0.988767,
  5197e-6,
  0.984872,
  5284e-6,
  0.982004,
  5489e-6,
  0.977714,
  5644e-6,
  0.973076,
  5769e-6,
  0.967565,
  5892e-6,
  0.961384,
  5996e-6,
  0.954435,
  606e-5,
  0.946303,
  6113e-6,
  0.937662,
  612e-5,
  0.927867,
  6122e-6,
  0.916475,
  6048e-6,
  0.90541,
  6031e-6,
  0.891591,
  5922e-6,
  0.877573,
  5789e-6,
  0.862511,
  5666e-6,
  0.846861,
  5515e-6,
  0.83068,
  5338e-6,
  0.815725,
  5155e-6,
  0.802321,
  4966e-6,
  0.787826,
  4754e-6,
  0.773454,
  456e-5,
  0.758224,
  4347e-6,
  0.74265,
  4144e-6,
  0.726729,
  3937e-6,
  0.710155,
  3736e-6,
  0.693312,
  3537e-6,
  0.67653,
  3344e-6,
  0.659444,
  316e-5,
  0.642051,
  2978e-6,
  0.625758,
  2806e-6,
  0.609615,
  2643e-6,
  0.592919,
  2485e-6,
  0.576298,
  2333e-6,
  0.559489,
  2195e-6,
  0.542891,
  2054e-6,
  0.526255,
  1934e-6,
  0.509853,
  1807e-6,
  0.494131,
  1698e-6,
  0.478114,
  1591e-6,
  0.462274,
  149e-5,
  0.446412,
  1395e-6,
  0.431274,
  131e-5,
  0.41635,
  1224e-6,
  0.401476,
  1148e-6,
  0.386993,
  1076e-6,
  1,
  4882e-6,
  1,
  4882e-6,
  1,
  4883e-6,
  0.999997,
  4885e-6,
  0.999988,
  489e-5,
  0.999974,
  4901e-6,
  0.999946,
  4922e-6,
  0.999897,
  4956e-6,
  0.999825,
  5009e-6,
  0.999718,
  5086e-6,
  0.999565,
  5194e-6,
  0.999352,
  5341e-6,
  0.999046,
  5535e-6,
  0.998492,
  577e-5,
  0.995564,
  5785e-6,
  0.993339,
  5864e-6,
  0.991834,
  606e-5,
  0.990496,
  6333e-6,
  0.987826,
  6519e-6,
  0.98383,
  6608e-6,
  0.98109,
  6855e-6,
  0.976131,
  6958e-6,
  0.971922,
  7142e-6,
  0.965901,
  7214e-6,
  0.959606,
  732e-5,
  0.952504,
  7358e-6,
  0.944365,
  7385e-6,
  0.935652,
  738e-5,
  0.925813,
  7336e-6,
  0.914397,
  7231e-6,
  0.903257,
  714e-5,
  0.890015,
  7001e-6,
  0.876014,
  6828e-6,
  0.861436,
  6656e-6,
  0.845752,
  6445e-6,
  0.829169,
  6216e-6,
  0.813435,
  5978e-6,
  0.799701,
  5757e-6,
  0.785726,
  5499e-6,
  0.77152,
  525e-5,
  0.75683,
  4996e-6,
  0.741951,
  4754e-6,
  0.726367,
  4508e-6,
  0.710537,
  4268e-6,
  0.693965,
  4035e-6,
  0.677724,
  3808e-6,
  0.66117,
  3594e-6,
  0.644274,
  3384e-6,
  0.627449,
  3182e-6,
  0.611645,
  2997e-6,
  0.595614,
  281e-5,
  0.579426,
  2643e-6,
  0.563016,
  2475e-6,
  0.546728,
  2326e-6,
  0.530539,
  2178e-6,
  0.514164,
  2042e-6,
  0.498344,
  1914e-6,
  0.482957,
  1792e-6,
  0.467336,
  1677e-6,
  0.451994,
  1576e-6,
  0.436514,
  1471e-6,
  0.42178,
  138e-5,
  0.407271,
  1292e-6,
  0.392822,
  121e-5,
  1,
  6374e-6,
  1,
  6374e-6,
  0.999999,
  6375e-6,
  0.999996,
  6377e-6,
  0.999987,
  6384e-6,
  0.999971,
  6397e-6,
  0.999939,
  6421e-6,
  0.999888,
  6462e-6,
  0.999807,
  6524e-6,
  0.999689,
  6615e-6,
  0.99952,
  6742e-6,
  0.999283,
  6913e-6,
  0.998936,
  7136e-6,
  0.998165,
  7385e-6,
  0.994847,
  7344e-6,
  0.993182,
  75e-4,
  0.991665,
  7725e-6,
  0.989708,
  7976e-6,
  0.986663,
  813e-5,
  0.983288,
  8304e-6,
  0.980104,
  8535e-6,
  0.974855,
  861e-5,
  0.97045,
  8791e-6,
  0.964509,
  8864e-6,
  0.957594,
  8903e-6,
  0.950546,
  8933e-6,
  0.942225,
  8901e-6,
  0.933365,
  8868e-6,
  0.923202,
  8732e-6,
  0.912605,
  8631e-6,
  0.901099,
  8474e-6,
  0.888177,
  8258e-6,
  0.873955,
  8018e-6,
  0.860091,
  779e-5,
  0.84434,
  7525e-6,
  0.828517,
  7241e-6,
  0.81239,
  6938e-6,
  0.79721,
  6648e-6,
  0.783489,
  6348e-6,
  0.769514,
  6042e-6,
  0.755419,
  5736e-6,
  0.741083,
  5444e-6,
  0.726059,
  5155e-6,
  0.710809,
  4871e-6,
  0.695052,
  4598e-6,
  0.678886,
  4334e-6,
  0.663042,
  408e-5,
  0.646634,
  3843e-6,
  0.630117,
  3609e-6,
  0.613804,
  3389e-6,
  0.598338,
  3185e-6,
  0.582687,
  2984e-6,
  0.566809,
  2801e-6,
  0.550817,
  2623e-6,
  0.534937,
  2458e-6,
  0.519151,
  2306e-6,
  0.503118,
  2155e-6,
  0.487723,
  202e-5,
  0.472725,
  1894e-6,
  0.457599,
  1771e-6,
  0.442558,
  1658e-6,
  0.427624,
  1555e-6,
  0.413171,
  1453e-6,
  0.399122,
  1365e-6,
  1,
  8265e-6,
  1,
  8265e-6,
  1,
  8266e-6,
  0.999996,
  8268e-6,
  0.999987,
  8276e-6,
  0.999967,
  8292e-6,
  0.999933,
  832e-5,
  0.999876,
  8368e-6,
  0.999786,
  844e-5,
  0.999655,
  8546e-6,
  0.999468,
  8693e-6,
  0.999203,
  8891e-6,
  0.998803,
  9144e-6,
  0.99748,
  9358e-6,
  0.994446,
  9333e-6,
  0.99292,
  9531e-6,
  0.991414,
  9789e-6,
  0.989049,
  0.010023,
  0.98582,
  0.010166,
  0.982441,
  0.010358,
  0.978595,
  0.010529,
  0.973495,
  0.010627,
  0.968405,
  0.010726,
  0.962717,
  0.010823,
  0.955478,
  0.01081,
  0.948275,
  0.010791,
  0.940006,
  0.010716,
  0.930831,
  0.010631,
  0.920648,
  0.010408,
  0.910205,
  0.010231,
  0.898445,
  0.010005,
  0.885986,
  9719e-6,
  0.872204,
  9407e-6,
  0.858436,
  9109e-6,
  0.843454,
  8766e-6,
  0.827437,
  8398e-6,
  0.811488,
  8037e-6,
  0.796039,
  7674e-6,
  0.781083,
  731e-5,
  0.767642,
  694e-5,
  0.753901,
  6575e-6,
  0.740131,
  6227e-6,
  0.725845,
  5884e-6,
  0.710991,
  5556e-6,
  0.696002,
  5231e-6,
  0.680461,
  4925e-6,
  0.664875,
  4635e-6,
  0.649273,
  4354e-6,
  0.63302,
  4087e-6,
  0.61705,
  3841e-6,
  0.601154,
  3596e-6,
  0.586008,
  3376e-6,
  0.570699,
  316e-5,
  0.555166,
  296e-5,
  0.539645,
  2776e-6,
  0.524159,
  2595e-6,
  0.508682,
  2433e-6,
  0.493163,
  2279e-6,
  0.478004,
  2131e-6,
  0.46347,
  1995e-6,
  0.448778,
  187e-5,
  0.434105,
  1747e-6,
  0.419576,
  1639e-6,
  0.405541,
  1533e-6,
  1,
  0.010646,
  1,
  0.010646,
  0.999999,
  0.010647,
  0.999995,
  0.01065,
  0.999985,
  0.010659,
  0.999964,
  0.010677,
  0.999925,
  0.010711,
  0.999861,
  0.010766,
  0.999763,
  0.01085,
  0.999616,
  0.010972,
  0.999408,
  0.011141,
  0.999112,
  0.011366,
  0.998637,
  0.011647,
  0.996223,
  0.011723,
  0.994006,
  0.011806,
  0.992444,
  0.012025,
  0.991028,
  0.012331,
  0.98803,
  0.012495,
  0.984816,
  0.012654,
  0.981399,
  0.012854,
  0.977085,
  0.012969,
  0.972154,
  0.013091,
  0.966617,
  0.013117,
  0.960628,
  0.013158,
  0.953295,
  0.013109,
  0.94575,
  0.012997,
  0.937654,
  0.01288,
  0.927716,
  0.012648,
  0.917932,
  0.012389,
  0.907719,
  0.012131,
  0.89584,
  0.011801,
  0.883526,
  0.011414,
  0.870301,
  0.011007,
  0.856272,
  0.010602,
  0.842251,
  0.010194,
  0.826466,
  9733e-6,
  0.810859,
  9285e-6,
  0.795051,
  8833e-6,
  0.780053,
  8403e-6,
  0.76575,
  7964e-6,
  0.752298,
  7525e-6,
  0.739153,
  7115e-6,
  0.725514,
  6704e-6,
  0.711473,
  6327e-6,
  0.696936,
  5952e-6,
  0.682126,
  5592e-6,
  0.667027,
  5254e-6,
  0.651875,
  4938e-6,
  0.636463,
  4628e-6,
  0.620641,
  4339e-6,
  0.604931,
  407e-5,
  0.589549,
  3809e-6,
  0.574712,
  357e-5,
  0.559775,
  3345e-6,
  0.544514,
  3125e-6,
  0.529555,
  2932e-6,
  0.514402,
  2742e-6,
  0.499302,
  2566e-6,
  0.484114,
  2399e-6,
  0.469308,
  2251e-6,
  0.455133,
  2102e-6,
  0.440939,
  1973e-6,
  0.426627,
  1844e-6,
  0.412509,
  1725e-6,
  1,
  0.013628,
  1,
  0.013628,
  0.999999,
  0.013629,
  0.999995,
  0.013633,
  0.999983,
  0.013643,
  0.99996,
  0.013664,
  0.999917,
  0.013702,
  0.999846,
  0.013765,
  0.999736,
  0.013862,
  0.999573,
  0.014001,
  0.99934,
  0.014193,
  0.999004,
  0.014446,
  0.998407,
  0.014749,
  0.995464,
  0.014731,
  0.993328,
  0.014828,
  0.991799,
  0.01508,
  0.990397,
  0.015432,
  0.986835,
  0.015501,
  0.983938,
  0.015731,
  0.980154,
  0.015875,
  0.975659,
  0.015958,
  0.970171,
  0.015983,
  0.964803,
  0.016008,
  0.958366,
  0.015948,
  0.950613,
  0.0158,
  0.942874,
  0.015584,
  0.935005,
  0.015429,
  0.924991,
  0.015074,
  0.914814,
  0.014676,
  0.904743,
  0.01431,
  0.893216,
  0.013869,
  0.880769,
  0.013371,
  0.868136,
  0.012861,
  0.85469,
  0.01234,
  0.840593,
  0.011809,
  0.825808,
  0.011253,
  0.81009,
  0.01071,
  0.79504,
  0.010164,
  0.779757,
  964e-5,
  0.764697,
  9119e-6,
  0.750913,
  8595e-6,
  0.738175,
  8116e-6,
  0.725242,
  7645e-6,
  0.711864,
  7189e-6,
  0.698009,
  6758e-6,
  0.683841,
  635e-5,
  0.669391,
  5955e-6,
  0.654731,
  5587e-6,
  0.639805,
  5236e-6,
  0.624789,
  4908e-6,
  0.609325,
  4594e-6,
  0.593975,
  4303e-6,
  0.578983,
  403e-5,
  0.564442,
  3771e-6,
  0.549835,
  3532e-6,
  0.535039,
  3303e-6,
  0.520403,
  3089e-6,
  0.505687,
  2893e-6,
  0.490939,
  2708e-6,
  0.476233,
  2534e-6,
  0.461624,
  2371e-6,
  0.447833,
  2221e-6,
  0.433992,
  2076e-6,
  0.420147,
  195e-5,
  1,
  0.017341,
  1,
  0.017342,
  0.999999,
  0.017343,
  0.999995,
  0.017347,
  0.999983,
  0.017358,
  0.999954,
  0.017382,
  0.999908,
  0.017426,
  0.999828,
  0.017497,
  0.999705,
  0.017606,
  0.999524,
  0.017763,
  0.999263,
  0.017978,
  0.998878,
  0.018258,
  0.998012,
  0.018555,
  0.994614,
  0.018426,
  0.993132,
  0.018638,
  0.991563,
  0.018907,
  0.989298,
  0.019158,
  0.986036,
  0.019252,
  0.982558,
  0.019406,
  0.978531,
  0.019486,
  0.974198,
  0.019585,
  0.968148,
  0.019475,
  0.962565,
  0.019428,
  0.956041,
  0.019299,
  0.947749,
  0.018989,
  0.94018,
  0.018704,
  0.93165,
  0.018346,
  0.921798,
  0.017878,
  0.911573,
  0.017362,
  0.901569,
  0.016848,
  0.890341,
  0.016265,
  0.877835,
  0.01562,
  0.865472,
  0.014952,
  0.852905,
  0.014327,
  0.838906,
  0.013664,
  0.824888,
  0.01299,
  0.809977,
  0.012322,
  0.794697,
  0.011657,
  0.780028,
  0.011031,
  0.765124,
  0.010424,
  0.750411,
  9822e-6,
  0.737264,
  9244e-6,
  0.724799,
  8687e-6,
  0.712253,
  8165e-6,
  0.699267,
  7673e-6,
  0.685618,
  7197e-6,
  0.671736,
  6739e-6,
  0.657777,
  6319e-6,
  0.643497,
  5924e-6,
  0.62889,
  5539e-6,
  0.614299,
  5193e-6,
  0.599197,
  486e-5,
  0.584175,
  4544e-6,
  0.569541,
  4258e-6,
  0.555193,
  3979e-6,
  0.540947,
  3724e-6,
  0.526593,
  3486e-6,
  0.512335,
  3261e-6,
  0.498017,
  3051e-6,
  0.483609,
  2855e-6,
  0.469368,
  2675e-6,
  0.455037,
  2499e-6,
  0.441493,
  2348e-6,
  0.428147,
  2199e-6,
  1,
  0.021942,
  1,
  0.021942,
  0.999998,
  0.021943,
  0.999993,
  0.021948,
  0.999981,
  0.021961,
  0.999949,
  0.021988,
  0.999896,
  0.022037,
  0.999808,
  0.022117,
  0.99967,
  0.022238,
  0.999466,
  0.022412,
  0.999174,
  0.022649,
  0.998725,
  0.022953,
  0.996979,
  0.023112,
  0.994317,
  0.023074,
  0.992781,
  0.02329,
  0.991191,
  0.023573,
  0.987787,
  0.023615,
  0.985092,
  0.023799,
  0.981121,
  0.023855,
  0.976924,
  0.023871,
  0.97218,
  0.02387,
  0.965956,
  0.02366,
  0.959998,
  0.023474,
  0.953245,
  0.023228,
  0.944445,
  0.022697,
  0.937087,
  0.022353,
  0.928341,
  0.021814,
  0.9184,
  0.021152,
  0.907959,
  0.020455,
  0.89808,
  0.019767,
  0.887047,
  0.018992,
  0.875221,
  0.018208,
  0.86269,
  0.017358,
  0.850735,
  0.016572,
  0.837545,
  0.015752,
  0.823639,
  0.014948,
  0.809699,
  0.014143,
  0.794797,
  0.013353,
  0.780578,
  0.012619,
  0.766019,
  0.011891,
  0.751447,
  0.011184,
  0.737275,
  0.010514,
  0.724545,
  9873e-6,
  0.712644,
  9266e-6,
  0.700432,
  869e-5,
  0.687664,
  8147e-6,
  0.674288,
  763e-5,
  0.660966,
  7144e-6,
  0.647264,
  6685e-6,
  0.633431,
  6266e-6,
  0.619133,
  5856e-6,
  0.604935,
  5482e-6,
  0.590236,
  5133e-6,
  0.575473,
  4791e-6,
  0.561228,
  4489e-6,
  0.547054,
  4202e-6,
  0.533175,
  3929e-6,
  0.519163,
  3674e-6,
  0.505328,
  3441e-6,
  0.491446,
  322e-5,
  0.477356,
  3013e-6,
  0.46356,
  2826e-6,
  0.449623,
  265e-5,
  0.436068,
  247e-5,
  1,
  0.027613,
  1,
  0.027614,
  0.999998,
  0.027615,
  0.999993,
  0.02762,
  0.999976,
  0.027634,
  0.999945,
  0.027664,
  0.999884,
  0.027718,
  0.999784,
  0.027806,
  0.99963,
  0.027939,
  0.999401,
  0.02813,
  0.999066,
  0.028386,
  0.998524,
  0.028703,
  0.995702,
  0.028626,
  0.993593,
  0.028673,
  0.992067,
  0.028899,
  0.990548,
  0.029213,
  0.986775,
  0.02913,
  0.984054,
  0.02931,
  0.979481,
  0.029188,
  0.975297,
  0.02916,
  0.96981,
  0.028954,
  0.963524,
  0.028628,
  0.957398,
  0.028313,
  0.950088,
  0.027847,
  0.941538,
  0.02718,
  0.933332,
  0.026539,
  0.924392,
  0.025778,
  0.914581,
  0.024916,
  0.904347,
  0.024024,
  0.894324,
  0.023123,
  0.883724,
  0.022153,
  0.872207,
  0.021136,
  0.859927,
  0.020105,
  0.848373,
  0.019126,
  0.836023,
  0.018131,
  0.82289,
  0.017172,
  0.809324,
  0.01622,
  0.795361,
  0.015262,
  0.781253,
  0.01439,
  0.767338,
  0.013533,
  0.753156,
  0.012724,
  0.739122,
  0.011945,
  0.725358,
  0.011205,
  0.712949,
  0.010487,
  0.701621,
  984e-5,
  0.689703,
  9215e-6,
  0.677216,
  8625e-6,
  0.664217,
  8069e-6,
  0.65137,
  7559e-6,
  0.638,
  7057e-6,
  0.62453,
  6613e-6,
  0.610601,
  6184e-6,
  0.59676,
  578e-5,
  0.582433,
  5409e-6,
  0.568026,
  5061e-6,
  0.55414,
  4735e-6,
  0.540178,
  4429e-6,
  0.526513,
  4144e-6,
  0.512954,
  3882e-6,
  0.499403,
  3629e-6,
  0.486026,
  3408e-6,
  0.472345,
  3186e-6,
  0.458828,
  2976e-6,
  0.445379,
  2794e-6,
  1,
  0.034572,
  1,
  0.034572,
  0.999999,
  0.034573,
  0.999991,
  0.034579,
  0.999974,
  0.034594,
  0.999937,
  0.034626,
  0.999869,
  0.034685,
  0.999757,
  0.03478,
  0.999582,
  0.034923,
  0.999322,
  0.035126,
  0.998939,
  0.035397,
  0.998219,
  0.035702,
  0.994974,
  0.035473,
  0.993201,
  0.035562,
  0.991573,
  0.035764,
  0.989301,
  0.035925,
  0.985712,
  0.035802,
  0.982411,
  0.035835,
  0.977827,
  0.035617,
  0.973278,
  0.03544,
  0.967397,
  0.035048,
  0.960696,
  0.03448,
  0.954349,
  0.033986,
  0.946066,
  0.033132,
  0.938012,
  0.032359,
  0.929413,
  0.031441,
  0.920355,
  0.03041,
  0.910586,
  0.029278,
  0.900609,
  0.028139,
  0.890093,
  0.02691,
  0.880013,
  0.025727,
  0.869001,
  0.024467,
  0.85751,
  0.023225,
  0.84582,
  0.022012,
  0.834383,
  0.020827,
  0.822158,
  0.019663,
  0.809056,
  0.018531,
  0.795832,
  0.017417,
  0.782547,
  0.016376,
  0.7689,
  0.015391,
  0.755526,
  0.014449,
  0.741681,
  0.013537,
  0.728178,
  0.012696,
  0.714642,
  0.011881,
  0.702756,
  0.011116,
  0.69175,
  0.010415,
  0.680159,
  9744e-6,
  0.668073,
  9119e-6,
  0.655405,
  8514e-6,
  0.642921,
  7976e-6,
  0.629993,
  7451e-6,
  0.616828,
  697e-5,
  0.603305,
  6524e-6,
  0.589833,
  6102e-6,
  0.575945,
  5708e-6,
  0.561745,
  5334e-6,
  0.548277,
  5e-3,
  0.534467,
  4676e-6,
  0.521032,
  4381e-6,
  0.507877,
  4103e-6,
  0.494654,
  3836e-6,
  0.481592,
  3587e-6,
  0.468509,
  3373e-6,
  0.455293,
  3162e-6,
  1,
  0.04307,
  1,
  0.04307,
  0.999998,
  0.043071,
  0.999991,
  0.043077,
  0.99997,
  0.043094,
  0.999928,
  0.043128,
  0.999852,
  0.043189,
  0.999724,
  0.04329,
  0.999527,
  0.04344,
  0.99923,
  0.043651,
  0.998783,
  0.043925,
  0.997507,
  0.04411,
  0.994418,
  0.043823,
  0.992864,
  0.04394,
  0.991127,
  0.044096,
  0.987331,
  0.043841,
  0.984819,
  0.043899,
  0.980384,
  0.043591,
  0.975846,
  0.043254,
  0.970748,
  0.042829,
  0.964303,
  0.042153,
  0.95772,
  0.041411,
  0.950747,
  0.040589,
  0.942533,
  0.039489,
  0.934045,
  0.038354,
  0.924942,
  0.037057,
  0.915811,
  0.035699,
  0.90612,
  0.03424,
  0.896434,
  0.032808,
  0.886021,
  0.031288,
  0.876081,
  0.029778,
  0.865608,
  0.028233,
  0.854924,
  0.026749,
  0.843607,
  0.02526,
  0.832456,
  0.023821,
  0.821342,
  0.022468,
  0.809303,
  0.02113,
  0.796468,
  0.019839,
  0.784046,
  0.018623,
  0.771262,
  0.017456,
  0.758118,
  0.016381,
  0.745075,
  0.015329,
  0.731926,
  0.014365,
  0.71863,
  0.013436,
  0.705414,
  0.01256,
  0.693792,
  0.011751,
  0.683108,
  0.011002,
  0.67183,
  0.010276,
  0.66015,
  962e-5,
  0.647907,
  898e-5,
  0.635734,
  8408e-6,
  0.623208,
  7862e-6,
  0.610438,
  735e-5,
  0.597345,
  6877e-6,
  0.584138,
  6435e-6,
  0.5707,
  6022e-6,
  0.556966,
  5632e-6,
  0.543607,
  5283e-6,
  0.530213,
  494e-5,
  0.516912,
  4623e-6,
  0.503916,
  4331e-6,
  0.491146,
  4069e-6,
  0.478439,
  3814e-6,
  0.465834,
  358e-5,
  1,
  0.053404,
  1,
  0.053404,
  0.999998,
  0.053406,
  0.999989,
  0.053412,
  0.999968,
  0.053428,
  0.999918,
  0.053463,
  0.99983,
  0.053526,
  0.999685,
  0.053628,
  0.999461,
  0.05378,
  0.999119,
  0.05399,
  0.998582,
  0.054252,
  0.995919,
  0.054032,
  0.993735,
  0.053891,
  0.992126,
  0.053956,
  0.990266,
  0.05404,
  0.986317,
  0.053606,
  0.983213,
  0.053442,
  0.978303,
  0.052862,
  0.973665,
  0.052336,
  0.968091,
  0.051617,
  0.961026,
  0.050543,
  0.954333,
  0.049523,
  0.946372,
  0.04817,
  0.938254,
  0.046767,
  0.929516,
  0.045234,
  0.920106,
  0.043508,
  0.910899,
  0.04174,
  0.901532,
  0.039939,
  0.891919,
  0.03809,
  0.882006,
  0.036234,
  0.871965,
  0.034344,
  0.862145,
  0.032483,
  0.852058,
  0.030668,
  0.84161,
  0.02891,
  0.830806,
  0.027208,
  0.820476,
  0.025609,
  0.809514,
  0.024039,
  0.797865,
  0.022538,
  0.785621,
  0.021123,
  0.773765,
  0.019791,
  0.761629,
  0.018523,
  0.748891,
  0.017336,
  0.736437,
  0.01623,
  0.723707,
  0.015178,
  0.710606,
  0.014179,
  0.698019,
  0.013259,
  0.686203,
  0.012389,
  0.675692,
  0.011598,
  0.664826,
  0.010833,
  0.65349,
  0.010135,
  0.641774,
  9478e-6,
  0.629794,
  8861e-6,
  0.617647,
  8285e-6,
  0.60534,
  7753e-6,
  0.592718,
  726e-5,
  0.579746,
  6797e-6,
  0.566763,
  6361e-6,
  0.553515,
  5952e-6,
  0.540118,
  5569e-6,
  0.527325,
  5231e-6,
  0.514265,
  4907e-6,
  0.501406,
  4603e-6,
  0.488922,
  4312e-6,
  0.476541,
  4047e-6,
  1,
  0.065918,
  1,
  0.065919,
  0.999998,
  0.06592,
  0.999988,
  0.065926,
  0.999963,
  0.065942,
  0.999907,
  0.065976,
  0.999806,
  0.066038,
  0.999639,
  0.066136,
  0.999378,
  0.066281,
  0.998985,
  0.066478,
  0.998285,
  0.066691,
  0.995071,
  0.066199,
  0.993172,
  0.066045,
  0.991438,
  0.06601,
  0.988428,
  0.065687,
  0.985218,
  0.065291,
  0.981128,
  0.064711,
  0.976015,
  0.063849,
  0.97097,
  0.062993,
  0.964582,
  0.061793,
  0.957383,
  0.060363,
  0.949969,
  0.058813,
  0.941843,
  0.057027,
  0.933624,
  0.055189,
  0.924543,
  0.053122,
  0.914919,
  0.05089,
  0.905773,
  0.048642,
  0.896434,
  0.046336,
  0.887195,
  0.044062,
  0.877706,
  0.04178,
  0.867719,
  0.03945,
  0.858587,
  0.037243,
  0.849317,
  0.035096,
  0.839585,
  0.032985,
  0.829856,
  0.031003,
  0.819589,
  0.029095,
  0.809714,
  0.027274,
  0.79934,
  0.025563,
  0.788224,
  0.023918,
  0.776619,
  0.022383,
  0.76521,
  0.02093,
  0.753716,
  0.019579,
  0.741564,
  0.0183,
  0.729413,
  0.017126,
  0.717146,
  0.015993,
  0.70436,
  0.014949,
  0.69219,
  0.013968,
  0.680289,
  0.013058,
  0.669611,
  0.01222,
  0.659113,
  0.011417,
  0.648148,
  0.010673,
  0.636905,
  999e-5,
  0.625154,
  9343e-6,
  0.613481,
  8748e-6,
  0.60154,
  8183e-6,
  0.58943,
  7669e-6,
  0.576828,
  7172e-6,
  0.564194,
  6727e-6,
  0.551501,
  6309e-6,
  0.538635,
  5922e-6,
  0.525724,
  5549e-6,
  0.513209,
  5202e-6,
  0.500457,
  4882e-6,
  0.48799,
  4572e-6,
  1,
  0.081013,
  1,
  0.081013,
  0.999997,
  0.081015,
  0.999985,
  0.08102,
  0.999956,
  0.081035,
  0.999893,
  0.081066,
  0.999777,
  0.08112,
  0.999583,
  0.081208,
  0.999281,
  0.081334,
  0.998813,
  0.081497,
  0.997597,
  0.081522,
  0.994379,
  0.08085,
  0.992744,
  0.080679,
  0.990745,
  0.080459,
  0.986646,
  0.079611,
  0.983611,
  0.079091,
  0.978869,
  0.078075,
  0.973475,
  0.076822,
  0.967845,
  0.075493,
  0.960778,
  0.073706,
  0.953333,
  0.071805,
  0.945274,
  0.069595,
  0.936955,
  0.067249,
  0.928319,
  0.064773,
  0.919075,
  0.062095,
  0.909114,
  0.059182,
  0.900137,
  0.056392,
  0.891069,
  0.053539,
  0.882262,
  0.050764,
  0.873232,
  0.047979,
  0.864042,
  0.045226,
  0.855002,
  0.042541,
  0.846569,
  0.040013,
  0.837714,
  0.037527,
  0.828918,
  0.035203,
  0.819783,
  0.033001,
  0.810129,
  0.030891,
  0.800866,
  0.028911,
  0.79093,
  0.027026,
  0.780593,
  0.025276,
  0.769511,
  0.023618,
  0.758558,
  0.022065,
  0.747632,
  0.020629,
  0.736146,
  0.019287,
  0.724093,
  0.018033,
  0.71234,
  0.016826,
  0.700201,
  0.015746,
  0.687949,
  0.014703,
  0.676163,
  0.013751,
  0.665001,
  0.012866,
  0.65472,
  0.012037,
  0.644213,
  0.01126,
  0.633382,
  0.010541,
  0.62212,
  9865e-6,
  0.610631,
  9233e-6,
  0.599078,
  8642e-6,
  0.587519,
  8118e-6,
  0.575505,
  7612e-6,
  0.563148,
  7139e-6,
  0.550828,
  6684e-6,
  0.538458,
  6277e-6,
  0.525905,
  5883e-6,
  0.513517,
  5527e-6,
  0.501395,
  5197e-6,
  1,
  0.099151,
  1,
  0.09915,
  0.999996,
  0.099152,
  0.999984,
  0.099156,
  0.999947,
  0.099167,
  0.999874,
  0.099191,
  0.999739,
  0.099233,
  0.999514,
  0.099298,
  0.999159,
  0.099388,
  0.998586,
  0.099484,
  0.995731,
  0.098842,
  0.993384,
  0.098276,
  0.991615,
  0.097927,
  0.989029,
  0.097343,
  0.985373,
  0.096354,
  0.981278,
  0.095231,
  0.975777,
  0.093623,
  0.970526,
  0.092022,
  0.963755,
  0.089891,
  0.956676,
  0.087606,
  0.948099,
  0.084775,
  0.939718,
  0.081864,
  0.931305,
  0.078857,
  0.922342,
  0.075613,
  0.912842,
  0.072147,
  0.903304,
  0.068619,
  0.89411,
  0.065059,
  0.885512,
  0.061602,
  0.877193,
  0.058243,
  0.86877,
  0.054898,
  0.860267,
  0.05161,
  0.851915,
  0.048468,
  0.843912,
  0.045445,
  0.83604,
  0.042561,
  0.828245,
  0.039875,
  0.820159,
  0.03732,
  0.81167,
  0.034916,
  0.802659,
  0.03264,
  0.793921,
  0.03049,
  0.784713,
  0.028486,
  0.774946,
  0.026619,
  0.76448,
  0.024859,
  0.753793,
  0.023211,
  0.743506,
  0.021704,
  0.732555,
  0.020284,
  0.720965,
  0.018965,
  0.709422,
  0.017719,
  0.697756,
  0.016563,
  0.685565,
  0.015483,
  0.673987,
  0.014489,
  0.66244,
  0.013561,
  0.651675,
  0.012696,
  0.641598,
  0.011879,
  0.63121,
  0.011126,
  0.620514,
  0.010437,
  0.609366,
  9787e-6,
  0.598137,
  9173e-6,
  0.586966,
  8598e-6,
  0.575549,
  8068e-6,
  0.563797,
  7573e-6,
  0.551758,
  7106e-6,
  0.539894,
  6684e-6,
  0.527901,
  6279e-6,
  0.515819,
  5905e-6,
  1,
  0.120864,
  1,
  0.120864,
  0.999996,
  0.120864,
  0.99998,
  0.120867,
  0.99994,
  0.120872,
  0.999852,
  0.120884,
  0.999693,
  0.120903,
  0.999426,
  0.120929,
  0.999002,
  0.120955,
  0.998235,
  0.120918,
  0.994608,
  0.119764,
  0.992997,
  0.119265,
  0.990968,
  0.11863,
  0.987002,
  0.117261,
  0.983524,
  0.116009,
  0.97875,
  0.114252,
  0.972652,
  0.11193,
  0.966613,
  0.109555,
  0.959275,
  0.106612,
  0.951272,
  0.103375,
  0.942323,
  0.099659,
  0.933679,
  0.095884,
  0.924822,
  0.091926,
  0.915742,
  0.087806,
  0.906348,
  0.083489,
  0.896883,
  0.079085,
  0.88774,
  0.074675,
  0.87986,
  0.070577,
  0.871998,
  0.066501,
  0.864325,
  0.062541,
  0.856685,
  0.058678,
  0.84925,
  0.055006,
  0.841719,
  0.051473,
  0.834755,
  0.04814,
  0.827853,
  0.045017,
  0.820888,
  0.042097,
  0.813616,
  0.03937,
  0.805767,
  0.036777,
  0.797338,
  0.034327,
  0.789122,
  0.032053,
  0.780601,
  0.029948,
  0.771424,
  0.027981,
  0.761502,
  0.026105,
  0.751166,
  0.024394,
  0.741276,
  0.022809,
  0.730898,
  0.021327,
  0.719878,
  0.019931,
  0.708379,
  0.018657,
  0.697165,
  0.017445,
  0.685554,
  0.016314,
  0.673631,
  0.015276,
  0.662385,
  0.0143,
  0.651059,
  0.013411,
  0.640451,
  0.012579,
  0.630536,
  0.011793,
  0.620316,
  0.011055,
  0.609722,
  0.010367,
  0.598804,
  973e-5,
  0.587871,
  9128e-6,
  0.577121,
  8589e-6,
  0.566019,
  8073e-6,
  0.554664,
  7597e-6,
  0.543101,
  7148e-6,
  0.531558,
  6734e-6,
  1,
  0.146767,
  1,
  0.146767,
  0.999997,
  0.146767,
  0.999977,
  0.146765,
  0.999929,
  0.146762,
  0.999823,
  0.146753,
  0.999633,
  0.146735,
  0.999314,
  0.146699,
  0.998796,
  0.14662,
  0.997124,
  0.146107,
  0.994062,
  0.144857,
  0.992154,
  0.144011,
  0.989186,
  0.142712,
  0.985279,
  0.140926,
  0.980826,
  0.13885,
  0.975056,
  0.136168,
  0.969005,
  0.133217,
  0.961554,
  0.12959,
  0.954206,
  0.125886,
  0.945046,
  0.121335,
  0.935678,
  0.116492,
  0.926748,
  0.111635,
  0.917764,
  0.106625,
  0.908358,
  0.101325,
  0.899219,
  0.096025,
  0.890089,
  0.090653,
  0.881488,
  0.08539,
  0.874031,
  0.080418,
  0.866932,
  0.075601,
  0.859976,
  0.070902,
  0.853375,
  0.066439,
  0.846971,
  0.062201,
  0.840483,
  0.058129,
  0.833969,
  0.054276,
  0.82806,
  0.050704,
  0.822128,
  0.047368,
  0.815989,
  0.044272,
  0.809336,
  0.041344,
  0.802177,
  0.038601,
  0.79441,
  0.036023,
  0.786573,
  0.033638,
  0.778619,
  0.031432,
  0.77,
  0.029362,
  0.760698,
  0.02741,
  0.750932,
  0.025615,
  0.740993,
  0.023974,
  0.731159,
  0.022418,
  0.720836,
  0.020989,
  0.709913,
  0.019641,
  0.698415,
  0.018382,
  0.68745,
  0.017222,
  0.676154,
  0.016151,
  0.664383,
  0.01514,
  0.6533,
  0.014187,
  0.642072,
  0.01331,
  0.631412,
  0.012493,
  0.621622,
  0.011741,
  0.611681,
  0.011036,
  0.60142,
  0.010377,
  0.59083,
  9756e-6,
  0.580254,
  9181e-6,
  0.569841,
  8647e-6,
  0.559224,
  8157e-6,
  0.548315,
  7679e-6,
  1,
  0.177563,
  1,
  0.177563,
  0.999994,
  0.177562,
  0.999972,
  0.177555,
  0.999914,
  0.177536,
  0.999787,
  0.177496,
  0.999556,
  0.17742,
  0.999165,
  0.177285,
  0.9985,
  0.177037,
  0.995388,
  0.175634,
  0.993102,
  0.174375,
  0.990992,
  0.173121,
  0.986932,
  0.170896,
  0.982786,
  0.16847,
  0.977592,
  0.165455,
  0.971075,
  0.161676,
  0.963967,
  0.157458,
  0.956397,
  0.152836,
  0.947489,
  0.147467,
  0.937564,
  0.14145,
  0.928182,
  0.135383,
  0.919027,
  0.129212,
  0.909618,
  0.12276,
  0.900492,
  0.116273,
  0.891671,
  0.1098,
  0.883146,
  0.103362,
  0.875151,
  0.09708,
  0.868338,
  0.091173,
  0.862033,
  0.085497,
  0.856107,
  0.080069,
  0.850644,
  0.074962,
  0.845261,
  0.070079,
  0.839885,
  0.065432,
  0.834609,
  0.061097,
  0.829083,
  0.056974,
  0.82404,
  0.053174,
  0.818968,
  0.049665,
  0.813496,
  0.046386,
  0.807533,
  0.043322,
  0.80099,
  0.04044,
  0.793891,
  0.037758,
  0.786281,
  0.035262,
  0.778773,
  0.032958,
  0.770737,
  0.030808,
  0.762094,
  0.028796,
  0.752898,
  0.026925,
  0.743306,
  0.025193,
  0.733416,
  0.023595,
  0.723742,
  0.022115,
  0.713542,
  0.020744,
  0.702755,
  0.019434,
  0.691484,
  0.018205,
  0.680531,
  0.017077,
  0.66953,
  0.016034,
  0.658126,
  0.015068,
  0.646933,
  0.014155,
  0.636107,
  0.013318,
  0.625271,
  0.012528,
  0.615225,
  0.011794,
  0.605678,
  0.011118,
  0.59583,
  0.010476,
  0.585704,
  9867e-6,
  0.575413,
  9297e-6,
  0.565373,
  8767e-6,
  1,
  0.214058,
  0.999999,
  0.214058,
  0.999994,
  0.214055,
  0.999966,
  0.214039,
  0.999893,
  0.213998,
  0.999737,
  0.21391,
  0.999449,
  0.213745,
  0.99896,
  0.213458,
  0.9979,
  0.212855,
  0.994278,
  0.210779,
  0.992254,
  0.20926,
  0.98881,
  0.206908,
  0.984715,
  0.204009,
  0.979738,
  0.200471,
  0.972884,
  0.195813,
  0.965996,
  0.190856,
  0.957974,
  0.185077,
  0.949155,
  0.17868,
  0.939288,
  0.171513,
  0.928996,
  0.163838,
  0.919563,
  0.156246,
  0.910004,
  0.148359,
  0.900791,
  0.140417,
  0.892135,
  0.132569,
  0.883803,
  0.124741,
  0.876034,
  0.117091,
  0.869219,
  0.109835,
  0.863062,
  0.102859,
  0.857795,
  0.096293,
  0.853009,
  0.090072,
  0.848603,
  0.08421,
  0.844335,
  0.078653,
  0.840208,
  0.07344,
  0.836035,
  0.068533,
  0.83172,
  0.063927,
  0.827135,
  0.059591,
  0.822797,
  0.05562,
  0.818387,
  0.051939,
  0.813565,
  0.048532,
  0.808142,
  0.045314,
  0.802212,
  0.042335,
  0.79573,
  0.039555,
  0.788741,
  0.036988,
  0.781093,
  0.034569,
  0.773597,
  0.03233,
  0.765622,
  0.030272,
  0.757083,
  0.028348,
  0.747992,
  0.026556,
  0.738591,
  0.024884,
  0.728719,
  0.023334,
  0.719146,
  0.021908,
  0.709165,
  0.020571,
  0.69875,
  0.019325,
  0.687884,
  0.018158,
  0.676818,
  0.017075,
  0.666247,
  0.016072,
  0.655284,
  0.015126,
  0.64401,
  0.014256,
  0.633353,
  0.013433,
  0.622674,
  0.012653,
  0.612265,
  0.011935,
  0.602455,
  0.011253,
  0.593147,
  0.010623,
  0.583592,
  0.010021,
  1,
  0.25717,
  1,
  0.25717,
  0.999992,
  0.257164,
  0.999958,
  0.257135,
  0.999864,
  0.25706,
  0.999666,
  0.256897,
  0.999302,
  0.256596,
  0.998663,
  0.25607,
  0.995607,
  0.254123,
  0.993094,
  0.252081,
  0.9907,
  0.249867,
  0.98594,
  0.246118,
  0.981214,
  0.242049,
  0.974966,
  0.236869,
  0.967589,
  0.230724,
  0.95915,
  0.223635,
  0.950257,
  0.21596,
  0.940165,
  0.207296,
  0.929396,
  0.197901,
  0.919288,
  0.188437,
  0.909428,
  0.178762,
  0.900105,
  0.169072,
  0.891418,
  0.159478,
  0.883347,
  0.15002,
  0.875992,
  0.140813,
  0.869466,
  0.13196,
  0.863699,
  0.123501,
  0.858553,
  0.115436,
  0.854379,
  0.107901,
  0.850894,
  0.10088,
  0.847632,
  0.09423,
  0.844571,
  0.087986,
  0.84163,
  0.082153,
  0.838542,
  0.076641,
  0.835412,
  0.071532,
  0.831899,
  0.066688,
  0.828177,
  0.062218,
  0.82416,
  0.058045,
  0.820393,
  0.054267,
  0.816068,
  0.050717,
  0.811201,
  0.047404,
  0.805785,
  0.044317,
  0.799878,
  0.041456,
  0.793469,
  0.038815,
  0.786473,
  0.036345,
  0.778874,
  0.034022,
  0.771277,
  0.03186,
  0.763426,
  0.029886,
  0.755044,
  0.028036,
  0.746161,
  0.026298,
  0.737124,
  0.02473,
  0.72761,
  0.023251,
  0.717822,
  0.021875,
  0.708279,
  0.020594,
  0.698333,
  0.019395,
  0.68802,
  0.018272,
  0.677321,
  0.017204,
  0.666504,
  0.016212,
  0.656184,
  0.015292,
  0.64556,
  0.014433,
  0.634636,
  0.013616,
  0.624124,
  0.012861,
  0.613914,
  0.012143,
  0.603589,
  0.011489,
  1,
  0.307946,
  0.999999,
  0.307945,
  0.999988,
  0.307934,
  0.999944,
  0.307886,
  0.999824,
  0.307756,
  0.999565,
  0.30748,
  0.999085,
  0.306966,
  0.998103,
  0.306004,
  0.994249,
  0.303028,
  0.991807,
  0.300435,
  0.987773,
  0.296554,
  0.982673,
  0.2916,
  0.976623,
  0.285641,
  0.968757,
  0.27815,
  0.959849,
  0.269529,
  0.950663,
  0.260248,
  0.940129,
  0.249704,
  0.92895,
  0.238291,
  0.917996,
  0.226501,
  0.907813,
  0.214669,
  0.898305,
  0.202835,
  0.889626,
  0.191158,
  0.88175,
  0.179695,
  0.874715,
  0.168548,
  0.868746,
  0.15792,
  0.863703,
  0.147807,
  0.859315,
  0.138149,
  0.855538,
  0.128993,
  0.852428,
  0.120414,
  0.850168,
  0.112498,
  0.848132,
  0.105054,
  0.846291,
  0.098109,
  0.844431,
  0.091594,
  0.842493,
  0.085506,
  0.840368,
  0.07982,
  0.83798,
  0.07451,
  0.83523,
  0.069542,
  0.832091,
  0.064909,
  0.828667,
  0.060629,
  0.824805,
  0.056652,
  0.820988,
  0.053023,
  0.816635,
  0.049636,
  0.811725,
  0.046466,
  0.806316,
  0.043508,
  0.800469,
  0.040787,
  0.794107,
  0.038255,
  0.787218,
  0.035882,
  0.779872,
  0.033679,
  0.772097,
  0.031638,
  0.764484,
  0.029738,
  0.756428,
  0.027958,
  0.748022,
  0.026315,
  0.739268,
  0.02478,
  0.73024,
  0.023339,
  0.720893,
  0.022003,
  0.71119,
  0.020755,
  0.701791,
  0.019584,
  0.692184,
  0.018489,
  0.682258,
  0.017454,
  0.67206,
  0.016487,
  0.661717,
  0.015596,
  0.651462,
  0.014752,
  0.641467,
  0.013973,
  0.631229,
  0.013236,
  1,
  0.367573,
  0.999999,
  0.367571,
  0.999984,
  0.367553,
  0.999925,
  0.367473,
  0.999759,
  0.367259,
  0.99941,
  0.366801,
  0.998739,
  0.365946,
  0.995529,
  0.363191,
  0.992875,
  0.360171,
  0.989135,
  0.355981,
  0.984166,
  0.350401,
  0.977871,
  0.343348,
  0.96951,
  0.334341,
  0.959964,
  0.323862,
  0.950162,
  0.312521,
  0.938882,
  0.299577,
  0.926992,
  0.285573,
  0.915589,
  0.271212,
  0.904791,
  0.256611,
  0.895177,
  0.242224,
  0.886403,
  0.227952,
  0.878957,
  0.214192,
  0.872418,
  0.200795,
  0.867029,
  0.188015,
  0.862835,
  0.175975,
  0.859411,
  0.164526,
  0.856655,
  0.153693,
  0.854519,
  0.14352,
  0.852828,
  0.13397,
  0.851412,
  0.124984,
  0.850609,
  0.116748,
  0.849855,
  0.10905,
  0.849017,
  0.101839,
  0.848079,
  0.095136,
  0.846911,
  0.088877,
  0.845445,
  0.083038,
  0.84362,
  0.077584,
  0.841411,
  0.072505,
  0.838768,
  0.067769,
  0.835801,
  0.063402,
  0.832341,
  0.05931,
  0.828424,
  0.055512,
  0.824312,
  0.052024,
  0.819918,
  0.048786,
  0.815072,
  0.04578,
  0.809863,
  0.043018,
  0.804164,
  0.040425,
  0.798034,
  0.038015,
  0.791436,
  0.035744,
  0.784498,
  0.033647,
  0.777125,
  0.031667,
  0.769365,
  0.029812,
  0.761579,
  0.0281,
  0.753746,
  0.026505,
  0.745573,
  0.025007,
  0.737083,
  0.023603,
  0.728545,
  0.02233,
  0.719691,
  0.021124,
  0.710569,
  0.019998,
  0.701216,
  0.018957,
  0.692094,
  0.01797,
  0.682909,
  0.017042,
  0.673509,
  0.016173,
  0.663863,
  0.015341,
  1,
  0.437395,
  0.999998,
  0.437394,
  0.99998,
  0.437363,
  0.999891,
  0.437232,
  0.999656,
  0.436877,
  0.999148,
  0.436121,
  0.997959,
  0.434564,
  0.993464,
  0.430134,
  0.990606,
  0.426077,
  0.985027,
  0.419397,
  0.978491,
  0.41118,
  0.969643,
  0.40048,
  0.959189,
  0.38769,
  0.948223,
  0.373575,
  0.935955,
  0.357622,
  0.923237,
  0.34043,
  0.911074,
  0.322735,
  0.899724,
  0.30479,
  0.890189,
  0.287392,
  0.881796,
  0.270248,
  0.874781,
  0.253659,
  0.869166,
  0.237786,
  0.864725,
  0.222618,
  0.861565,
  0.208356,
  0.859284,
  0.194867,
  0.857677,
  0.18212,
  0.856714,
  0.17018,
  0.856155,
  0.158969,
  0.8558,
  0.148413,
  0.855672,
  0.138578,
  0.855538,
  0.129345,
  0.855689,
  0.120861,
  0.855767,
  0.112969,
  0.855618,
  0.105593,
  0.85525,
  0.098745,
  0.854583,
  0.092373,
  0.853534,
  0.086414,
  0.852061,
  0.080834,
  0.850253,
  0.075677,
  0.848004,
  0.070861,
  0.845333,
  0.066378,
  0.842376,
  0.062263,
  0.838956,
  0.058411,
  0.835121,
  0.054833,
  0.830842,
  0.051484,
  0.826212,
  0.048355,
  0.821522,
  0.045471,
  0.816551,
  0.042826,
  0.811211,
  0.040361,
  0.805479,
  0.038039,
  0.799409,
  0.035874,
  0.79306,
  0.033873,
  0.786395,
  0.031998,
  0.779416,
  0.030241,
  0.77214,
  0.028595,
  0.764636,
  0.027075,
  0.756836,
  0.025635,
  0.749315,
  0.024303,
  0.741561,
  0.02305,
  0.733589,
  0.02188,
  0.725479,
  0.020784,
  0.717255,
  0.01977,
  0.708829,
  0.018817,
  0.700191,
  0.017911,
  1,
  0.518937,
  0.999998,
  0.518933,
  0.999967,
  0.518883,
  0.999832,
  0.51866,
  0.999466,
  0.518057,
  0.998644,
  0.516752,
  0.994458,
  0.512347,
  0.991223,
  0.507675,
  0.985515,
  0.500188,
  0.978308,
  0.490408,
  0.968359,
  0.477357,
  0.95682,
  0.461752,
  0.943929,
  0.443796,
  0.930224,
  0.423893,
  0.916514,
  0.402682,
  0.903653,
  0.380914,
  0.892315,
  0.359212,
  0.882942,
  0.338102,
  0.875438,
  0.31773,
  0.869642,
  0.298186,
  0.865304,
  0.279491,
  0.862382,
  0.261804,
  0.860666,
  0.245146,
  0.859788,
  0.229406,
  0.859608,
  0.214605,
  0.859912,
  0.200691,
  0.86053,
  0.187623,
  0.861368,
  0.17539,
  0.862237,
  0.163901,
  0.863127,
  0.153175,
  0.863923,
  0.143147,
  0.864567,
  0.133781,
  0.865013,
  0.125042,
  0.86539,
  0.116952,
  0.865591,
  0.109476,
  0.865517,
  0.102542,
  0.865084,
  0.096069,
  0.864309,
  0.09005,
  0.863151,
  0.084433,
  0.861649,
  0.079222,
  0.859742,
  0.074348,
  0.857446,
  0.069796,
  0.854757,
  0.065536,
  0.851783,
  0.061608,
  0.848516,
  0.05797,
  0.844897,
  0.054574,
  0.840956,
  0.051417,
  0.836676,
  0.04846,
  0.832075,
  0.045693,
  0.827191,
  0.043118,
  0.822295,
  0.040772,
  0.817294,
  0.038603,
  0.812013,
  0.036568,
  0.806465,
  0.034655,
  0.800691,
  0.032872,
  0.794709,
  0.031211,
  0.788493,
  0.02965,
  0.782049,
  0.028178,
  0.775403,
  0.026797,
  0.76857,
  0.0255,
  0.761536,
  0.024276,
  0.754303,
  0.023114,
  0.74692,
  0.022031,
  0.739745,
  0.021019,
  1,
  0.613914,
  0.999996,
  0.613907,
  0.999942,
  0.613814,
  0.999704,
  0.613407,
  0.999046,
  0.612302,
  0.995516,
  0.608266,
  0.991726,
  0.602863,
  0.985157,
  0.593956,
  0.97642,
  0.581748,
  0.964404,
  0.565183,
  0.950601,
  0.545273,
  0.935158,
  0.522129,
  0.919364,
  0.496782,
  0.904754,
  0.470571,
  0.89176,
  0.444037,
  0.881492,
  0.418322,
  0.873656,
  0.393522,
  0.868053,
  0.369795,
  0.864336,
  0.347171,
  0.862259,
  0.325737,
  0.861556,
  0.305532,
  0.861776,
  0.286416,
  0.862661,
  0.268355,
  0.864015,
  0.251334,
  0.865711,
  0.235352,
  0.867519,
  0.220302,
  0.869351,
  0.206161,
  0.871144,
  0.192908,
  0.872839,
  0.180505,
  0.874307,
  0.168848,
  0.875667,
  0.158021,
  0.876758,
  0.147877,
  0.87764,
  0.138441,
  0.878237,
  0.129627,
  0.878563,
  0.121415,
  0.878572,
  0.113741,
  0.87842,
  0.106652,
  0.878057,
  0.100097,
  0.877413,
  0.094013,
  0.87646,
  0.088346,
  0.875233,
  0.083092,
  0.8737,
  0.078198,
  0.871873,
  0.07364,
  0.86978,
  0.06941,
  0.867405,
  0.06547,
  0.864751,
  0.061791,
  0.861818,
  0.058349,
  0.858645,
  0.055144,
  0.855307,
  0.052189,
  0.851736,
  0.049433,
  0.847927,
  0.04685,
  0.843888,
  0.044426,
  0.839629,
  0.04215,
  0.835158,
  0.040008,
  0.830509,
  0.038008,
  0.825714,
  0.036149,
  0.820729,
  0.034396,
  0.815751,
  0.032778,
  0.810752,
  0.031275,
  0.805587,
  0.029854,
  0.800317,
  0.02854,
  0.79489,
  0.027295,
  0.789314,
  0.026114,
  0.783593,
  0.024994,
  1,
  0.724258,
  0.999992,
  0.724243,
  0.99987,
  0.724044,
  0.999336,
  0.72317,
  0.996271,
  0.719432,
  0.991159,
  0.712576,
  0.982465,
  0.700927,
  0.97049,
  0.684297,
  0.953973,
  0.661244,
  0.935546,
  0.633804,
  0.916596,
  0.603071,
  0.899353,
  0.57105,
  0.885216,
  0.539206,
  0.875076,
  0.508714,
  0.868334,
  0.479571,
  0.864414,
  0.451796,
  0.862678,
  0.425328,
  0.862835,
  0.400352,
  0.864067,
  0.376532,
  0.866086,
  0.35391,
  0.868557,
  0.332424,
  0.871271,
  0.312053,
  0.874058,
  0.292764,
  0.8768,
  0.27453,
  0.87939,
  0.257297,
  0.8819,
  0.24114,
  0.884187,
  0.225934,
  0.886262,
  0.211669,
  0.888119,
  0.198311,
  0.889709,
  0.185783,
  0.891054,
  0.174063,
  0.892196,
  0.163143,
  0.893101,
  0.152952,
  0.893803,
  0.143475,
  0.894277,
  0.134647,
  0.894532,
  0.126434,
  0.894576,
  0.1188,
  0.894393,
  0.111694,
  0.893976,
  0.105069,
  0.893346,
  0.098908,
  0.892502,
  0.093172,
  0.891441,
  0.087828,
  0.890276,
  0.082903,
  0.888972,
  0.078351,
  0.887469,
  0.074108,
  0.885785,
  0.070163,
  0.883914,
  0.066484,
  0.881872,
  0.063057,
  0.879651,
  0.059853,
  0.877267,
  0.056862,
  0.874717,
  0.05406,
  0.872012,
  0.051438,
  0.869157,
  0.048981,
  0.866155,
  0.046673,
  0.863014,
  0.044506,
  0.859748,
  0.042473,
  0.856416,
  0.040596,
  0.852958,
  0.038827,
  0.849382,
  0.037162,
  0.845694,
  0.035596,
  0.841893,
  0.034115,
  0.837981,
  0.032714,
  0.833963,
  0.031386,
  0.829847,
  0.030128,
  1,
  0.85214,
  0.999969,
  0.852095,
  0.999483,
  0.851408,
  0.994545,
  0.84579,
  0.986188,
  0.835231,
  0.969847,
  0.814687,
  0.945951,
  0.783735,
  0.91917,
  0.746074,
  0.895488,
  0.706938,
  0.878232,
  0.669534,
  0.868252,
  0.635168,
  0.863873,
  0.603069,
  0.863369,
  0.572514,
  0.86545,
  0.543169,
  0.868803,
  0.514578,
  0.872794,
  0.486762,
  0.87702,
  0.459811,
  0.881054,
  0.433654,
  0.884974,
  0.408574,
  0.888587,
  0.384525,
  0.891877,
  0.36156,
  0.894793,
  0.339661,
  0.89743,
  0.318913,
  0.899796,
  0.299302,
  0.901943,
  0.280843,
  0.903858,
  0.263481,
  0.905574,
  0.247197,
  0.907069,
  0.231915,
  0.908379,
  0.217614,
  0.90952,
  0.20425,
  0.910483,
  0.191758,
  0.91128,
  0.180092,
  0.911936,
  0.169222,
  0.912454,
  0.159098,
  0.912835,
  0.149668,
  0.913078,
  0.140884,
  0.913192,
  0.132709,
  0.913175,
  0.125095,
  0.91304,
  0.118012,
  0.912781,
  0.111417,
  0.91241,
  0.105281,
  0.911924,
  0.099569,
  0.911331,
  0.094253,
  0.910637,
  0.089308,
  0.90984,
  0.0847,
  0.908941,
  0.080404,
  0.907944,
  0.076398,
  0.906857,
  0.072664,
  0.90568,
  0.069178,
  0.904416,
  0.065922,
  0.903067,
  0.062878,
  0.901637,
  0.060031,
  0.900128,
  0.057365,
  0.898544,
  0.054867,
  0.89689,
  0.052527,
  0.895165,
  0.050331,
  0.893371,
  0.048267,
  0.891572,
  0.04636,
  0.889763,
  0.0446,
  0.887894,
  0.042945,
  0.885967,
  0.041388,
  0.883984,
  0.039922,
  0.881945,
  0.03854,
  0.879854,
  0.037236,
  0.999804,
  0.995833,
  0.938155,
  0.933611,
  0.864755,
  0.854311,
  0.888594,
  0.865264,
  0.905575,
  0.863922,
  0.915125,
  0.850558,
  0.920665,
  0.829254,
  0.924073,
  0.802578,
  0.926304,
  0.772211,
  0.927829,
  0.739366,
  0.928924,
  0.705033,
  0.92973,
  0.670019,
  0.930339,
  0.634993,
  0.930811,
  0.600485,
  0.931191,
  0.566897,
  0.93149,
  0.534485,
  0.931737,
  0.503429,
  0.931939,
  0.473811,
  0.932108,
  0.445668,
  0.93225,
  0.418993,
  0.932371,
  0.393762,
  0.932474,
  0.369939,
  0.932562,
  0.347479,
  0.932638,
  0.326336,
  0.932703,
  0.306462,
  0.93276,
  0.287805,
  0.932809,
  0.270313,
  0.932851,
  0.253933,
  0.932887,
  0.23861,
  0.932917,
  0.224289,
  0.932943,
  0.210917,
  0.932965,
  0.19844,
  0.932982,
  0.186807,
  0.932995,
  0.175966,
  0.933005,
  0.165869,
  0.933011,
  0.156468,
  0.933013,
  0.147719,
  0.933013,
  0.139579,
  0.93301,
  0.132007,
  0.933004,
  0.124965,
  0.932994,
  0.118416,
  0.932982,
  0.112326,
  0.932968,
  0.106663,
  0.93295,
  0.101397,
  0.932931,
  0.096499,
  0.932908,
  0.091944,
  0.932883,
  0.087706,
  0.932856,
  0.083762,
  0.932827,
  0.080092,
  0.932796,
  0.076675,
  0.932762,
  0.073494,
  0.932727,
  0.07053,
  0.932689,
  0.067768,
  0.93265,
  0.065193,
  0.932609,
  0.062792,
  0.932565,
  0.060552,
  0.932521,
  0.058461,
  0.932474,
  0.056508,
  0.932427,
  0.054684,
  0.932377,
  0.052979,
  0.932326,
  0.051385,
  0.932274,
  0.049894,
  0.93222,
  0.048497,
  0.932164,
  0.04719
]);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/shadow.js
var SHADOW_DEPTH_SHADER_WGSL = (
  /* wgsl */
  `
struct LightVP { viewProj: mat4x4f, };
@group(0) @binding(0) var<uniform> lp: LightVP;
@group(0) @binding(1) var<storage, read> skinMats: array<mat4x4f>;
@group(0) @binding(2) var texSampler: sampler;
@group(1) @binding(0) var diffuseTexture: texture_2d<f32>;
struct MaterialDiffuse { diffuse: vec4f, };
@group(1) @binding(1) var<uniform> material: MaterialDiffuse;

struct VSOut {
  @builtin(position) position: vec4f,
  @location(0) uv: vec2f,
};

@vertex fn vs(@location(0) position: vec3f, @location(1) normal: vec3f, @location(2) uv: vec2f,
  @location(3) joints0: vec4<u32>, @location(4) weights0: vec4<f32>) -> VSOut {
  let pos4 = vec4f(position, 1.0);
  let ws = weights0.x + weights0.y + weights0.z + weights0.w;
  let inv = select(1.0, 1.0 / ws, ws > 0.0001);
  let nw = select(vec4f(1.0,0.0,0.0,0.0), weights0 * inv, ws > 0.0001);
  var sp = vec4f(0.0);
  for (var i = 0u; i < 4u; i++) { sp += (skinMats[joints0[i]] * pos4) * nw[i]; }
  var out: VSOut;
  out.position = lp.viewProj * vec4f(sp.xyz, 1.0);
  out.uv = uv;
  return out;
}

@fragment fn fs(in: VSOut) {
  let alpha = textureSample(diffuseTexture, texSampler, in.uv).a * material.diffuse.a;
  if (alpha < 0.5) { discard; }
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/ground.js
var GROUND_SHADOW_SHADER_WGSL = (
  /* wgsl */
  `
struct CameraUniforms { view: mat4x4f, projection: mat4x4f, viewPos: vec3f, _p: f32, };
struct Light { direction: vec4f, color: vec4f, };
struct LightUniforms { ambientColor: vec4f, lights: array<Light, 4>, };
struct GroundShadowMat {
  diffuseColor: vec3f, fadeStart: f32,
  fadeEnd: f32, shadowStrength: f32, pcfTexel: f32, gridSpacing: f32,
  gridLineWidth: f32, gridLineOpacity: f32, noiseStrength: f32, opacity: f32,
  gridLineColor: vec3f, _pad2: f32,
};
struct LightVP { viewProj: mat4x4f, };
@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(0) @binding(1) var<uniform> light: LightUniforms;
@group(0) @binding(2) var shadowMap: texture_depth_2d;
@group(0) @binding(3) var shadowSampler: sampler_comparison;
@group(0) @binding(4) var<uniform> material: GroundShadowMat;
@group(0) @binding(5) var<uniform> lightVP: LightVP;

fn hash2(p: vec2f) -> f32 {
  var p3 = fract(vec3f(p.x, p.y, p.x) * 0.1031);
  p3 += dot(p3, vec3f(p3.y + 33.33, p3.z + 33.33, p3.x + 33.33));
  return fract((p3.x + p3.y) * p3.z);
}
fn valueNoise(p: vec2f) -> f32 {
  let i = floor(p);
  let f = fract(p);
  let u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash2(i), hash2(i + vec2f(1.0, 0.0)), u.x),
             mix(hash2(i + vec2f(0.0, 1.0)), hash2(i + vec2f(1.0, 1.0)), u.x), u.y);
}
fn fbmNoise(p: vec2f) -> f32 {
  var v = 0.0;
  var a = 0.5;
  var pp = p;
  for (var i = 0; i < 4; i++) {
    v += a * valueNoise(pp);
    pp *= 2.0;
    a *= 0.5;
  }
  return v;
}

struct VO { @builtin(position) position: vec4f, @location(0) worldPos: vec3f, @location(1) normal: vec3f, };
@vertex fn vs(@location(0) position: vec3f, @location(1) normal: vec3f, @location(2) uv: vec2f) -> VO {
  var o: VO; o.worldPos = position; o.normal = normal;
  o.position = camera.projection * camera.view * vec4f(position, 1.0); return o;
}
struct FSOut { @location(0) color: vec4f, @location(1) mask: vec4f };
@fragment fn fs(i: VO) -> FSOut {
  // Derivatives first, unconditionally: WGSL requires fwidth in uniform control
  // flow and everything below branches on world position.
  let gp = i.worldPos.xz / material.gridSpacing;
  let gridDeriv = fwidth(gp);

  var out: FSOut;
  let n = normalize(i.normal);
  let centerDist = length(i.worldPos.xz);
  let edgeFade = 1.0 - smoothstep(0.0, 1.0, clamp((centerDist - material.fadeStart) / max(material.fadeEnd - material.fadeStart, 0.001), 0.0, 1.0));

  // Past the radial fade every term below is multiplied by edgeFade and the
  // pixel is fully transparent. Shading it anyway produces nothing.
  if (edgeFade <= 0.0) {
    out.color = vec4f(0.0);
    out.mask = vec4f(0.0, 1.0, 0.0, 0.0);
    return out;
  }

  let lclip = lightVP.viewProj * vec4f(i.worldPos, 1.0);
  let ndc = lclip.xyz / max(lclip.w, 1e-6);
  // Outside the light's frustum there IS no shadow information \u2014 the clamped
  // border samples compare against unrelated depths and read "shadowed",
  // darkening the whole far plane with a visible band at the frustum edge
  // (masked by the opaque surface normally, glaring in green-screen mode where
  // only the shadow-catcher term renders). Fade to fully lit near the border.
  let inZ = select(0.0, 1.0, ndc.z > 0.0 && ndc.z < 1.0);
  let frustum = (1.0 - smoothstep(0.88, 0.96, abs(ndc.x))) * (1.0 - smoothstep(0.88, 0.96, abs(ndc.y))) * inZ;

  // THE cost of this shader, measured: a full-screen ground ran 25 shadow
  // comparisons per pixel, and each one is hardware-bilinear, so ~100 depth
  // samples per pixel. Gutting the rest of the shader changed nothing; cutting
  // this is what makes looking down cheap.
  //
  // 3x3 at two-texel spacing covers the same +/-2 texel penumbra the 5x5 at
  // one-texel spacing did \u2014 that kernel was oversampled, its taps overlapping
  // almost entirely once the comparison sampler's own 2x2 filter is counted.
  // Nine taps instead of twenty-five for the same blur radius.
  //
  // Skipped altogether outside the light frustum, where the mix below discards
  // the result anyway: the shadow map covers a small area around the character
  // and the ground is vastly larger than it.
  var vis = 1.0;
  if (frustum > 0.0) {
    let suv = vec2f(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    let suv_c = clamp(suv, vec2f(0.02), vec2f(0.98));
    let st = material.pcfTexel * 2.0;
    let compareZ = ndc.z - 0.0035;
    var acc = 0.0;
    for (var y = -1; y <= 1; y++) {
      for (var x = -1; x <= 1; x++) {
        // ...Level, not the implicit-derivative form: identical on a single-mip
        // shadow map, and legal inside this branch.
        acc += textureSampleCompareLevel(shadowMap, shadowSampler, suv_c + vec2f(f32(x), f32(y)) * st, compareZ);
      }
    }
    vis = mix(1.0, acc * (1.0 / 9.0), frustum);
  }

  // Frosted/matte micro-texture. Scenes leaving it at zero were still paying
  // sixteen hash rounds a pixel for a tint of exactly 1.
  var noiseTint = 1.0;
  if (material.noiseStrength != 0.0) {
    let noiseVal = fbmNoise(i.worldPos.xz * 3.0);
    noiseTint = 1.0 + (noiseVal - 0.5) * material.noiseStrength;
  }

  // Grid lines \u2014 anti-aliased via screen-space derivatives
  let gridFrac = abs(fract(gp - 0.5) - 0.5);
  let halfLine = material.gridLineWidth * 0.5;
  let gridLine = 1.0 - min(
    smoothstep(halfLine - gridDeriv.x, halfLine + gridDeriv.x, gridFrac.x),
    smoothstep(halfLine - gridDeriv.y, halfLine + gridDeriv.y, gridFrac.y)
  );
  let sun = light.ambientColor.xyz + light.lights[0].color.xyz * light.lights[0].color.w * max(dot(n, -light.lights[0].direction.xyz), 0.0);
  let dark = (1.0 - vis) * material.shadowStrength;
  var baseColor = material.diffuseColor * sun * (1.0 - dark * 0.65);
  baseColor *= noiseTint;
  let finalColor = mix(baseColor, material.gridLineColor, gridLine * material.gridLineOpacity * edgeFade);
  // Whole-ground opacity fades the SURFACE (color, grid) but the shadow stays \u2014
  // as opacity drops, the received shadow becomes a translucent dark layer
  // (Blender's Shadow Catcher), so models still feel grounded on a photo or
  // 360 backdrop. At opacity 1 this reduces exactly to the plain surface.
  let surfA = edgeFade * material.opacity;
  let catchA = dark * 0.65 * edgeFade * (1.0 - material.opacity);
  let outA = surfA + catchA;
  out.color = vec4f(finalColor * surfA, outA);
  // mask.r = 0: ground never contributes to bloom. mask.g = 1.0 with src.a =
  // outA turns the aux blend into alpha-over, so the drawable alpha goes
  // from outA at the center to 0 at the radial edge \u2014 letting the page
  // background show through under the premultiplied canvas alphaMode.
  out.mask = vec4f(0.0, 1.0, 0.0, outA);
  return out;
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/outline.js
var OUTLINE_SHADER_WGSL = (
  /* wgsl */
  `
struct CameraUniforms {
  view: mat4x4f,
  projection: mat4x4f,
  viewPos: vec3f,
  // Render-target height in device pixels (engine writes it each frame);
  // width is recovered via the projection matrix's aspect.
  viewportHeight: f32,
};

struct MaterialUniforms {
  edgeColor: vec4f,
  edgeSize: f32,
  _padding1: f32,
  _padding2: f32,
  _padding3: f32,
};

@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(0) @binding(1) var edgeSampler: sampler;
@group(1) @binding(0) var<storage, read> skinMats: array<mat4x4f>;
@group(2) @binding(0) var<uniform> material: MaterialUniforms;
@group(2) @binding(1) var diffuseTexture: texture_2d<f32>;

struct VertexOutput {
  @builtin(position) position: vec4f,
  @location(0) uv: vec2f,
};

@vertex fn vs(
  @location(0) position: vec3f,
  @location(1) normal: vec3f,
  @location(2) uv: vec2f,
  @location(3) joints0: vec4<u32>,
  @location(4) weights0: vec4<f32>
) -> VertexOutput {
  var output: VertexOutput;
  let pos4 = vec4f(position, 1.0);

  let weightSum = weights0.x + weights0.y + weights0.z + weights0.w;
  let invWeightSum = select(1.0, 1.0 / weightSum, weightSum > 0.0001);
  let normalizedWeights = select(vec4f(1.0, 0.0, 0.0, 0.0), weights0 * invWeightSum, weightSum > 0.0001);

  var skinnedPos = vec4f(0.0, 0.0, 0.0, 0.0);
  var skinnedNrm = vec3f(0.0, 0.0, 0.0);
  for (var i = 0u; i < 4u; i++) {
    let j = joints0[i];
    let w = normalizedWeights[i];
    let m = skinMats[j];
    skinnedPos += (m * pos4) * w;
    let r3 = mat3x3f(m[0].xyz, m[1].xyz, m[2].xyz);
    skinnedNrm += (r3 * normal) * w;
  }
  let worldPos = skinnedPos.xyz;
  let worldNormal = normalize(skinnedNrm);

  let clipPos = camera.projection * camera.view * vec4f(worldPos, 1.0);

  // babylon-mmd: screenNormal = normalize((view * worldNormal).xy)
  let viewNormal = (camera.view * vec4f(worldNormal, 0.0)).xyz;
  let snLen = length(viewNormal.xy);
  let screenNormal = select(vec2f(0.0, 0.0), viewNormal.xy / snLen, snLen > 1e-5);

  // Reference-height normalization (babylon-mmd ships this variant commented
  // out as \`renderHeight = 1080\`): thickness is a constant FRACTION of the
  // frame \u2014 2\xB7edgeSize px at 1080p \u2014 so retina DPR and 4K export don't thin
  // the rims to sub-pixel. Width follows the projection aspect.
  // projection[1][1]/projection[0][0] = width/height for a symmetric frustum.
  let aspect = camera.projection[1][1] / camera.projection[0][0];
  let viewport = vec2f(1080.0 * aspect, 1080.0);

  // NDC offset = edgeSize \xB7 4/viewport, \xD7w so the perspective divide cancels:
  // constant screen thickness at any distance (babylon-mmd parity).
  let offset = screenNormal * (material.edgeSize * 4.0 / viewport) * clipPos.w;
  output.position = vec4f(clipPos.xy + offset, clipPos.z, clipPos.w);
  output.uv = uv;
  return output;
}

struct FSOut { @location(0) color: vec4f, @location(1) mask: vec4f };
@fragment fn fs(input: VertexOutput) -> FSOut {
  // Rim alpha FOLLOWS the fabric's texture alpha instead of a hard alpha test:
  // MMD draws blend-material edges solid (only cutout materials alpha-test), so
  // a 0.4 discard erased the whole hull on semi-transparent cloth \u2014 stockinged
  // legs crossing lost their outline entirely. Modulating instead keeps a
  // proportional rim on sheer weave (never a solid black hull) and still
  // discards true cut-out margins like hair-card borders.
  let texA = textureSample(diffuseTexture, edgeSampler, input.uv).a;
  if (texA < 0.05) {
    discard;
  }
  var out: FSOut;
  out.color = vec4f(material.edgeColor.rgb, material.edgeColor.a * texA);
  out.mask = vec4f(1.0, 1.0, 0.0, out.color.a);
  return out;
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/depth-prepass.js
var TRANSPARENT_DEPTH_PREPASS_WGSL = (
  /* wgsl */
  `
struct CameraUniforms { view: mat4x4f, projection: mat4x4f, viewPos: vec3f, _p: f32, };
struct MaterialUniforms {
  diffuseColor: vec3f,
  alpha: f32,
};

@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(0) @binding(2) var diffuseSampler: sampler;
@group(1) @binding(0) var<storage, read> skinMats: array<mat4x4f>;
@group(2) @binding(0) var diffuseTexture: texture_2d<f32>;
@group(2) @binding(1) var<uniform> material: MaterialUniforms;

struct VSOut {
  @builtin(position) position: vec4f,
  @location(0) uv: vec2f,
};

@vertex fn vs(
  @location(0) position: vec3f,
  @location(1) normal: vec3f,
  @location(2) uv: vec2f,
  @location(3) joints0: vec4<u32>,
  @location(4) weights0: vec4<f32>,
) -> VSOut {
  let pos4 = vec4f(position, 1.0);
  let weightSum = weights0.x + weights0.y + weights0.z + weights0.w;
  let invWeightSum = select(1.0, 1.0 / weightSum, weightSum > 0.0001);
  let w = select(vec4f(1.0, 0.0, 0.0, 0.0), weights0 * invWeightSum, weightSum > 0.0001);
  var skinned = vec4f(0.0);
  for (var i = 0u; i < 4u; i++) {
    skinned += (skinMats[joints0[i]] * pos4) * w[i];
  }
  var o: VSOut;
  o.position = camera.projection * camera.view * vec4f(skinned.xyz, 1.0);
  o.uv = uv;
  return o;
}

@fragment fn fs(in: VSOut) {
  let a = material.alpha * textureSample(diffuseTexture, diffuseSampler, in.uv).a;
  if (a < 0.5) { discard; }
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/selection.js
var SELECTION_MASK_SHADER_WGSL = (
  /* wgsl */
  `
struct CameraUniforms { view: mat4x4f, projection: mat4x4f, viewPos: vec3f, _pad: f32 };
@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(1) @binding(0) var<storage, read> skinMats: array<mat4x4f>;

@vertex fn vs(
  @location(0) position: vec3f,
  @location(3) joints0: vec4<u32>,
  @location(4) weights0: vec4<f32>
) -> @builtin(position) vec4f {
  let ws = weights0.x + weights0.y + weights0.z + weights0.w;
  let inv = select(1.0, 1.0 / ws, ws > 0.0001);
  let nw = select(vec4f(1.0, 0.0, 0.0, 0.0), weights0 * inv, ws > 0.0001);
  var sp = vec4f(0.0);
  for (var i = 0u; i < 4u; i++) {
    sp += (skinMats[joints0[i]] * vec4f(position, 1.0)) * nw[i];
  }
  return camera.projection * camera.view * vec4f(sp.xyz, 1.0);
}

@fragment fn fs() -> @location(0) vec4f { return vec4f(1.0, 0.0, 0.0, 0.0); }
`
);
var SELECTION_EDGE_SHADER_WGSL = (
  /* wgsl */
  `
@group(0) @binding(0) var maskTex: texture_2d<f32>;
@group(0) @binding(1) var maskSamp: sampler;
struct Params { thickness: f32, _pad0: f32, _pad1: f32, _pad2: f32 };
@group(0) @binding(2) var<uniform> params: Params;

@vertex fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4f {
  let x = f32((vi & 1u) << 2u) - 1.0;
  let y = f32((vi & 2u) << 1u) - 1.0;
  return vec4f(x, y, 0.0, 1.0);
}

@fragment fn fs(@builtin(position) fragCoord: vec4f) -> @location(0) vec4f {
  let dims = vec2f(textureDimensions(maskTex));
  let uv = fragCoord.xy / dims;
  let center = textureSample(maskTex, maskSamp, uv).r;
  if (center > 0.5) { discard; }
  let t = params.thickness / dims;
  var m: f32 = 0.0;
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f(-t.x,  0.0)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f( t.x,  0.0)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f( 0.0, -t.y)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f( 0.0,  t.y)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f(-t.x, -t.y)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f( t.x, -t.y)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f(-t.x,  t.y)).r);
  m = max(m, textureSample(maskTex, maskSamp, uv + vec2f( t.x,  t.y)).r);
  if (m < 0.05) { discard; }
  return vec4f(1.0, 1.0, 0.0, m);
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/gizmo.js
var GIZMO_SHADER_WGSL = (
  /* wgsl */
  `
struct CameraUniforms { view: mat4x4f, projection: mat4x4f, viewPos: vec3f, _pad: f32 };
struct Transform {
  model: mat4x4f,
  viewport: vec2f,
  thicknessPx: f32,
  _pad: f32,
};
struct Color { rgba: vec4f };

@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(0) @binding(1) var<uniform> transform: Transform;
@group(1) @binding(0) var<uniform> col: Color;

struct VSOut {
  @builtin(position) pos: vec4f,
  @location(0) side: f32,
  @location(1) axisT: f32,
}

@vertex fn vs(
  @location(0) position: vec3f,
  @location(1) segDir: vec3f,
  @location(2) side: f32,
  @location(3) axisT: f32,
) -> VSOut {
  let vp = camera.projection * camera.view * transform.model;
  let c0 = vp * vec4f(position, 1.0);
  let c1 = vp * vec4f(position + segDir, 1.0);
  let w0 = max(abs(c0.w), 1e-6);
  let w1 = max(abs(c1.w), 1e-6);
  let s0 = (c0.xy / w0) * 0.5 * transform.viewport;
  let s1 = (c1.xy / w1) * 0.5 * transform.viewport;
  let tangent = normalize(s1 - s0);
  let normalPx = vec2f(-tangent.y, tangent.x);
  // Axes render thinner than rings. axisT < 0 \u2192 ring (full thickness); else \u2192 axis (reduced).
  let thicknessMul = select(0.60, 1.0, axisT < 0.0);
  let offsetPx = normalPx * side * transform.thicknessPx * 0.5 * thicknessMul;
  let offsetClip = (offsetPx / (0.5 * transform.viewport)) * c0.w;
  var out: VSOut;
  out.pos = vec4f(c0.xy + offsetClip, c0.z, c0.w);
  out.side = side;
  out.axisT = axisT;
  return out;
}

@fragment fn fs(in: VSOut) -> @location(0) vec4f {
  // Center-bright, edges fade. abs(side) is 0 at ribbon center, 1 at ribbon edges.
  let edge = 1.0 - smoothstep(0.55, 1.0, abs(in.side));
  var alpha = col.rgba.a * edge;

  // Dash + dim the inside-ring portion of axes. axisT is -1 for ring fragments,
  // 0..1 along axes (0 at bone center, 1 at axis tip). Boundary 0.63 \u2248 where the
  // hit zone starts (ring radius 0.8 + 0.05 margin, over axis length 1.35).
  let isInsideRingAxis = in.axisT >= 0.0 && in.axisT < 0.63;
  if (isInsideRingAxis) {
    // ~8 dash cycles inside the ring \u2014 readable without feeling busy.
    let phase = fract(in.axisT * 12.0);
    if (phase > 0.55) { discard; }
    alpha = alpha * 0.40;
  }

  return vec4f(col.rgba.rgb, alpha);
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/bloom.js
var FULLSCREEN_VS = (
  /* wgsl */
  `
@vertex fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4f {
  let x = f32((vi & 1u) << 2u) - 1.0;
  let y = f32((vi & 2u) << 1u) - 1.0;
  return vec4f(x, y, 0.0, 1.0);
}
`
);
var BLOOM_BLIT_SHADER_WGSL = `${FULLSCREEN_VS}
@group(0) @binding(0) var hdrTex: texture_2d<f32>;
@group(0) @binding(1) var<uniform> prefilter: vec4<f32>; // threshold, knee, clamp, _unused
@group(0) @binding(2) var maskTex: texture_2d<f32>;

fn luminance(c: vec3f) -> f32 {
  return dot(max(c, vec3f(0.0)), vec3f(0.2126, 0.7152, 0.0722));
}
fn fetch(c: vec2<i32>, clampV: f32) -> vec3f {
  let d = vec2<i32>(textureDimensions(hdrTex));
  let cc = clamp(c, vec2<i32>(0), d - vec2<i32>(1));
  let s = textureLoad(hdrTex, cc, 0);
  // hdrTex is rg11b10ufloat (no alpha channel). Alpha lives in maskTex.g, written
  // alongside the bloom mask in .r by the scene pass. Scene uses src-alpha blend
  // with clear alpha 0 \u2192 hdr rgb is premultiplied; divide by the aux alpha to
  // recover straight color before the Karis luminance weighting.
  let aux = textureLoad(maskTex, cc, 0);
  let mask = aux.r;
  let rgb = max(s.rgb / max(aux.g, 1e-6), vec3f(0.0));
  let masked = rgb * mask;
  // Blender clamps each tap BEFORE Karis average (eevee_bloom: color = min(clampIntensity, color)).
  return select(masked, min(masked, vec3f(clampV)), clampV > 0.0);
}

@fragment fn fs(@builtin(position) p: vec4f) -> @location(0) vec4f {
  let dst = vec2<i32>(p.xy - vec2f(0.5));
  let base = dst * 2;
  let clampV = prefilter.z;
  let a = fetch(base + vec2<i32>(0, 0), clampV);
  let b = fetch(base + vec2<i32>(1, 0), clampV);
  let c = fetch(base + vec2<i32>(0, 1), clampV);
  let d = fetch(base + vec2<i32>(1, 1), clampV);
  // Karis partial average: weight each tap by 1/(1+luma) \u2014 suppresses fireflies.
  let wa = 1.0 / (1.0 + luminance(a));
  let wb = 1.0 / (1.0 + luminance(b));
  let wc = 1.0 / (1.0 + luminance(c));
  let wd = 1.0 / (1.0 + luminance(d));
  let avg = (a * wa + b * wb + c * wc + d * wd) / max(wa + wb + wc + wd, 1e-6);
  // EEVEE quadratic threshold (brightness = max-channel, then soft-knee curve).
  let bright = max(avg.r, max(avg.g, avg.b));
  let soft = clamp(bright - prefilter.x + prefilter.y, 0.0, 2.0 * prefilter.y);
  let q = (soft * soft) / (4.0 * max(prefilter.y, 1e-4) + 1e-6);
  let contrib = max(q, bright - prefilter.x) / max(bright, 1e-4);
  return vec4f(max(avg * contrib, vec3f(0.0)), 1.0);
}
`;
var BLOOM_DOWNSAMPLE_SHADER_WGSL = `${FULLSCREEN_VS}
@group(0) @binding(0) var srcTex: texture_2d<f32>;
@group(0) @binding(1) var srcSamp: sampler;

fn samp(uv: vec2f, off: vec2f) -> vec3f {
  return textureSampleLevel(srcTex, srcSamp, uv + off, 0.0).rgb;
}

@fragment fn fs(@builtin(position) p: vec4f) -> @location(0) vec4f {
  let srcDims = vec2f(textureDimensions(srcTex));
  let t = 1.0 / srcDims;
  // fragCoord.xy reports pixel centers (e.g. 0.5,0.5 for first pixel) \u2014 divide by dst dims directly.
  let dstDims = srcDims * 0.5;
  let uv = p.xy / max(dstDims, vec2f(1.0));
  let A = samp(uv, t * vec2f(-2.0, -2.0));
  let B = samp(uv, t * vec2f( 0.0, -2.0));
  let C = samp(uv, t * vec2f( 2.0, -2.0));
  let D = samp(uv, t * vec2f(-1.0, -1.0));
  let E = samp(uv, t * vec2f( 1.0, -1.0));
  let F = samp(uv, t * vec2f(-2.0,  0.0));
  let G = samp(uv, t * vec2f( 0.0,  0.0));
  let H = samp(uv, t * vec2f( 2.0,  0.0));
  let I = samp(uv, t * vec2f(-1.0,  1.0));
  let J = samp(uv, t * vec2f( 1.0,  1.0));
  let K = samp(uv, t * vec2f(-2.0,  2.0));
  let L = samp(uv, t * vec2f( 0.0,  2.0));
  let M = samp(uv, t * vec2f( 2.0,  2.0));
  var o = (D + E + I + J) * (0.5 / 4.0);
  o = o + (A + B + G + F) * (0.125 / 4.0);
  o = o + (B + C + H + G) * (0.125 / 4.0);
  o = o + (F + G + L + K) * (0.125 / 4.0);
  o = o + (G + H + M + L) * (0.125 / 4.0);
  return vec4f(o, 1.0);
}
`;
var BLOOM_UPSAMPLE_SHADER_WGSL = `${FULLSCREEN_VS}
@group(0) @binding(0) var srcTex: texture_2d<f32>;   // coarser accumulator
@group(0) @binding(1) var baseTex: texture_2d<f32>;  // matching downsample mip
@group(0) @binding(2) var srcSamp: sampler;
@group(0) @binding(3) var<uniform> upU: vec4<f32>;   // sampleScale, _, _, _

@fragment fn fs(@builtin(position) p: vec4f) -> @location(0) vec4f {
  let srcDims = vec2f(textureDimensions(srcTex));
  let baseDims = vec2f(textureDimensions(baseTex));
  let uv = p.xy / max(baseDims, vec2f(1.0));
  let t = upU.x / srcDims;
  var o = textureSampleLevel(srcTex, srcSamp, uv + t * vec2f(-1.0, -1.0), 0.0).rgb * 1.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f( 0.0, -1.0), 0.0).rgb * 2.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f( 1.0, -1.0), 0.0).rgb * 1.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f(-1.0,  0.0), 0.0).rgb * 2.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f( 0.0,  0.0), 0.0).rgb * 4.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f( 1.0,  0.0), 0.0).rgb * 2.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f(-1.0,  1.0), 0.0).rgb * 1.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f( 0.0,  1.0), 0.0).rgb * 2.0;
  o = o + textureSampleLevel(srcTex, srcSamp, uv + t * vec2f( 1.0,  1.0), 0.0).rgb * 1.0;
  o = o * (1.0 / 16.0);
  let base = textureSampleLevel(baseTex, srcSamp, uv, 0.0).rgb;
  return vec4f(o + base, 1.0);
}
`;

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/composite.js
var COMPOSITE_HEAD = (
  /* wgsl */
  `
// Pipeline-override constant: the engine creates two composite pipelines, one
// with APPLY_GAMMA=false (gamma=1 fast path) and one with APPLY_GAMMA=true.
// The 'if (APPLY_GAMMA)' below is resolved at pipeline-compile time \u2014 the
// dead branch is dropped by the shader compiler (no runtime branch, no pow
// invocation on Safari's Metal backend in the common case).
override APPLY_GAMMA: bool = true;

@group(0) @binding(0) var hdrTex: texture_2d<f32>;
@group(0) @binding(1) var bloomTex: texture_2d<f32>;   // bloomUpTexture mip 0 (full pyramid top)
@group(0) @binding(2) var bloomSamp: sampler;
@group(0) @binding(3) var<uniform> viewU: array<vec4<f32>, 10>;
// Aux mask/alpha texture. .r = bloom mask (unused here; bloom blit uses it).
// .g = accumulated canvas alpha (what hdr.a carried before the HDR format
// became rg11b10ufloat). We unpremultiply HDR by this alpha for tonemap, then
// re-premultiply the tonemapped color for output so the premultiplied canvas
// alphaMode composites the WebGPU surface over the page background correctly.
@group(0) @binding(4) var maskTex: texture_2d<f32>;
// Filmic tone curve baked to a WIDTH\xD71 r16float LUT (bakeFilmicLut on the CPU side).
// Domain: log2(linear) mapped to [0,13]. Replaces the old array<f32,14> that was indexed
// by a runtime u32 (a Metal-backend smell \u2014 dynamic local-array indexing lowers to a
// per-invocation copy/switch) and interpolated piecewise-linearly (C0, so segment slope
// discontinuities showed as Mach bands in smooth skin/shadow gradients). The LUT is a
// monotone-cubic (Fritsch\u2013Carlson) fit through the same 14 anchors \u2014 same values, C1
// continuity kills the banding \u2014 sampled with hardware linear filtering.
@group(0) @binding(5) var filmicLut: texture_2d<f32>;
// viewU[0] = (exposure, invGamma, _, _);  viewU[1] = (tint.rgb, intensity)
// viewU[2] = (background.rgb, mode) \u2014 display-space sRGB, composited UNDER the
//            scene post-tonemap. BASE-layer mode: 0 transparent (DOM shows),
//            1 solid color, 2 = 360 equirect skybox sampled by view ray. A user
//            WGSL effect is a separate LAYER over the base (viewU[6].y flag).
// viewU[3] = (camera right, tanHalfFov\xB7aspect); viewU[4] = (camera up, tanHalfFov);
// viewU[5] = (camera forward, _) \u2014 refreshed per frame while skybox/effect active.
// viewU[6] = (time seconds, effect on/off, canvas width, canvas height).
// viewU[7] = (grade offset.rgb, contrast);  viewU[8] = (grade power.rgb, saturation);
// viewU[9] = (grade slope.rgb, grade on/off) \u2014 see grade() below.
// invGamma = 1/gamma precomputed on CPU \u2014 avoids a per-pixel divide.
@group(0) @binding(6) var bgEquirect: texture_2d<f32>;

// Must match FILMIC_LUT_WIDTH in engine.ts (bakeFilmicLut).
const FILMIC_LUT_W: f32 = 256.0;

fn filmic(x: f32) -> f32 {
  // Reference checkpoints (Blender 3.6 Filmic MHC, sobotka/filmic-blender
  // look_medium-high-contrast.spi1d): linear 0.18 \u2192 ~0.395, linear 1.0 \u2192 ~0.83.
  // NOTE: version-pinned to Blender 3.6 \u2014 4.x defaults to AgX, not Filmic.
  let t = clamp(log2(max(x, 1e-10)) + 10.0, 0.0, 13.0);
  // Map t\u2208[0,13] to the texel-center of baked sample j = t\xB7(W-1)/13.
  let u = (t * (FILMIC_LUT_W - 1.0) / 13.0 + 0.5) / FILMIC_LUT_W;
  // textureSampleLevel (explicit LOD, no derivatives) is legal in non-uniform flow.
  return textureSampleLevel(filmicLut, bloomSamp, vec2f(u, 0.5), 0.0).r;
}

/** Canvas size in pixels \u2014 for user background effects (aspect correction). */
fn bgResolution() -> vec2f { return viewU[6].zw; }

/** Color grading, applied to the tonemapped SCENE (not the background \u2014 see the
 *  call site). The core is ASC CDL, the film-industry interchange standard:
 *
 *      out = (in \xB7 slope + offset) ^ power        then saturation  (SOP \u2192 SAT)
 *
 *  Using the real standard rather than invented controls means a look authored
 *  here maps onto any grading tool. slope/offset/power are derived on the CPU
 *  from the UI's shadow/midtone/highlight colors (see setColorGrading), so the
 *  per-pixel cost is one mul-add, one pow, one lerp. */
fn grade(c: vec3f) -> vec3f {
  var x = pow(max(c * viewU[9].xyz + viewU[7].xyz, vec3f(0.0)), viewU[8].xyz);
  // Contrast pivots on 0.5 \u2014 display-referred midpoint, since we grade post-Filmic.
  x = (x - vec3f(0.5)) * viewU[7].w + vec3f(0.5);
  // Rec.709 luma, matching the ASC SAT node.
  let luma = dot(x, vec3f(0.2126, 0.7152, 0.0722));
  return max(mix(vec3f(luma), x, viewU[8].w), vec3f(0.0));
}
`
);
var COMPOSITE_BODY = (
  /* wgsl */
  `
@vertex fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4f {
  let x = f32((vi & 1u) << 2u) - 1.0;
  let y = f32((vi & 2u) << 1u) - 1.0;
  return vec4f(x, y, 0.0, 1.0);
}

@fragment fn fs(@builtin(position) fragCoord: vec4f) -> @location(0) vec4f {
  let coord = vec2<i32>(fragCoord.xy);
  let hdr = textureLoad(hdrTex, coord, 0);
  let alpha = textureLoad(maskTex, coord, 0).g;
  let a = max(alpha, 1e-6);
  let straight = hdr.rgb / a;
  let fullSz = vec2f(textureDimensions(hdrTex));
  // Bloom is at half-res (pyramid mip 0). Sampler interpolates back to full-res UVs.
  // fragCoord.xy is already at pixel center (e.g. 0.5, 0.5 for first pixel).
  let bloomUv = fragCoord.xy / max(fullSz, vec2f(1.0));
  let tint = viewU[1].xyz;
  let intensity = viewU[1].w;
  let bloom = textureSampleLevel(bloomTex, bloomSamp, bloomUv, 0.0).rgb * tint * intensity;
  let combined = straight + bloom;
  let exposed = combined * exp2(viewU[0].x);
  let tm = vec3f(filmic(exposed.r), filmic(exposed.g), filmic(exposed.b));
  var disp = max(tm, vec3f(0.0));
  // Grade the SCENE only, before the display gamma. Deliberately not applied to
  // the background: it keeps a picked background color exactly as picked, and \u2014
  // load-bearing \u2014 leaves green-screen mode's key color unshifted so chroma
  // keying still works. Skipped entirely when the grade is neutral.
  if (viewU[9].w > 0.5) {
    disp = grade(disp);
  }
  if (APPLY_GAMMA) {
    disp = pow(disp, vec3f(viewU[0].y));
  }
  // Composite over the background in display space (premultiplied out). The
  // background is TWO layers: a base (transparent / solid color / 360 equirect)
  // and an optional user WGSL effect over-composited onto it.
  let bg = viewU[2];
  var bgA = select(0.0, 1.0, bg.w > 0.5);
  var bgPm = bg.rgb * bgA;  // premultiplied accumulator
  let fxOn = viewU[6].y > 0.5;
  if ((bg.w > 1.5 || fxOn) COVERAGE_GATE) {
    // The equirect and any effect both need this pixel's world-space view ray,
    // rebuilt from the camera basis. The dome sits at infinity (no parallax) \u2014
    // PhotoDome-style, display-only.
    let ndc = vec2f(fragCoord.x / fullSz.x * 2.0 - 1.0, 1.0 - fragCoord.y / fullSz.y * 2.0);
    let dir = normalize(viewU[5].xyz + ndc.x * viewU[3].w * viewU[3].xyz + ndc.y * viewU[4].w * viewU[4].xyz);
    if (bg.w > 1.5) {
      // LH world (+Z forward): longitude = atan2(x, z), Babylon-PhotoDome convention.
      let su = 0.5 + atan2(dir.x, dir.z) * 0.15915494309;  // 1/(2\u03C0)
      let sv = 0.5 - asin(clamp(dir.y, -1.0, 1.0)) * 0.31830988618;  // 1/\u03C0
      bgPm = textureSampleLevel(bgEquirect, bloomSamp, vec2f(su, sv), 0.0).rgb;
    }
    BG_EFFECT_CALL
  }
  return vec4f(disp * alpha + bgPm * (1.0 - alpha), alpha + bgA * (1.0 - alpha));
}
`
);
var NO_EFFECT_CALL = `_ = dir;`;
var EFFECT_CALL = (
  /* wgsl */
  `
    if (fxOn) {
      let bgUv = vec2f(fragCoord.x / fullSz.x, 1.0 - fragCoord.y / fullSz.y);
      let fx = clamp(background(dir, bgUv, viewU[6].x), vec4f(0.0), vec4f(1.0));
      bgPm = fx.rgb * fx.a + bgPm * (1.0 - fx.a);
      bgA = fx.a + bgA * (1.0 - fx.a);
    }
`
);
var USES_DERIVATIVES = /\b(?:fwidth|dpdx|dpdy)(?:Fine|Coarse)?\s*\(/;
function coverageGate(effect) {
  const gated = !effect || !USES_DERIVATIVES.test(effect.wgsl);
  return gated ? "&& alpha < 0.999" : "";
}
function buildCompositeShader(effect) {
  if (!effect)
    return COMPOSITE_HEAD + COMPOSITE_BODY.replace("BG_EFFECT_CALL", NO_EFFECT_CALL).replace("COVERAGE_GATE", coverageGate(null));
  return COMPOSITE_HEAD + "\n// \u2500\u2500 user background effect (setBackgroundEffect) \u2500\u2500\n" + effect.paramsDecl + "\n" + effect.wgsl + "\n" + COMPOSITE_BODY.replace("BG_EFFECT_CALL", EFFECT_CALL.trim()).replace("COVERAGE_GATE", coverageGate(effect));
}
var COMPOSITE_SHADER_WGSL = buildCompositeShader(null);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/pick.js
var PICK_SHADER_WGSL = (
  /* wgsl */
  `
struct CameraUniforms {
  view: mat4x4f,
  projection: mat4x4f,
  viewPos: vec3f,
  _padding: f32,
};
struct PickId {
  modelId: f32,
  materialId: f32,
  _p1: f32,
  _p2: f32,
};

@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(1) @binding(0) var<storage, read> skinMats: array<mat4x4f>;
@group(2) @binding(0) var<uniform> pickId: PickId;

struct VSOut {
  @builtin(position) pos: vec4f,
  @interpolate(flat) @location(0) boneId: u32,
}

@vertex fn vs(
  @location(0) position: vec3f,
  @location(1) normal: vec3f,
  @location(2) uv: vec2f,
  @location(3) joints0: vec4<u32>,
  @location(4) weights0: vec4<f32>
) -> VSOut {
  let pos4 = vec4f(position, 1.0);
  let weightSum = weights0.x + weights0.y + weights0.z + weights0.w;
  let invWeightSum = select(1.0, 1.0 / weightSum, weightSum > 0.0001);
  let nw = select(vec4f(1.0, 0.0, 0.0, 0.0), weights0 * invWeightSum, weightSum > 0.0001);
  var sp = vec4f(0.0);
  for (var i = 0u; i < 4u; i++) { sp += (skinMats[joints0[i]] * pos4) * nw[i]; }

  // Dominant joint for this vertex \u2014 index of max weight component.
  var maxW: f32 = nw.x;
  var idx: u32 = joints0.x;
  if (nw.y > maxW) { maxW = nw.y; idx = joints0.y; }
  if (nw.z > maxW) { maxW = nw.z; idx = joints0.z; }
  if (nw.w > maxW) { maxW = nw.w; idx = joints0.w; }

  var out: VSOut;
  out.pos = camera.projection * camera.view * vec4f(sp.xyz, 1.0);
  out.boneId = idx;
  return out;
}

@fragment fn fs(in: VSOut) -> @location(0) vec4f {
  return vec4f(
    pickId.modelId / 255.0,
    pickId.materialId / 255.0,
    f32(in.boneId) / 255.0,
    1.0
  );
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/passes/mipmap.js
var MIPMAP_BLIT_SHADER_WGSL = (
  /* wgsl */
  `
@group(0) @binding(0) var src: texture_2d<f32>;
@group(0) @binding(1) var samp: sampler;
@vertex fn vs(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4f {
  let x = f32((vi & 1u) << 2u) - 1.0;
  let y = f32((vi & 2u) << 1u) - 1.0;
  return vec4f(x, y, 0.0, 1.0);
}
@fragment fn fs(@builtin(position) p: vec4f) -> @location(0) vec4f {
  let dstDims = vec2f(textureDimensions(src)) * 0.5;
  let uv = p.xy / max(dstDims, vec2f(1.0));
  return textureSampleLevel(src, samp, uv, 0.0);
}
`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/schema.js
var MAX_NODES = 64;
var MAX_PARAMS = 16;

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/registry.js
function fmtFloat(x) {
  if (!Number.isFinite(x))
    throw new Error(`non-finite literal: ${x}`);
  const s = String(x);
  return /[.e]/.test(s) ? s : s + ".0";
}
function fmtValue(value, type) {
  if (typeof value === "number") {
    if (type === "float")
      return fmtFloat(value);
    if (type === "color" || type === "vector")
      return `vec3f(${fmtFloat(value)})`;
    return `vec4f(vec3f(${fmtFloat(value)}), 1.0)`;
  }
  if (value.length === 3) {
    const [x, y, z] = value;
    if (type === "vec4")
      return `vec4f(${fmtFloat(x)}, ${fmtFloat(y)}, ${fmtFloat(z)}, 1.0)`;
    if (type === "float")
      throw new Error(`vector literal on float socket`);
    if (x === y && y === z)
      return `vec3f(${fmtFloat(x)})`;
    return `vec3f(${fmtFloat(x)}, ${fmtFloat(y)}, ${fmtFloat(z)})`;
  }
  if (type !== "vec4")
    throw new Error(`vec4 literal on ${type} socket`);
  return `vec4f(${value.map(fmtFloat).join(", ")})`;
}
function literalFits(value, type) {
  if (typeof value === "number")
    return true;
  if (value.length === 3)
    return type !== "float";
  return type === "vec4";
}
function canConvert(from, to) {
  if (from === to)
    return true;
  if (from === "color" && to === "float")
    return true;
  if (from === "float" && (to === "color" || to === "vector"))
    return true;
  if (from === "color" && to === "vector" || from === "vector" && to === "color")
    return true;
  return false;
}
function convert(from, to, expr) {
  if (from === to)
    return expr;
  if (from === "color" && to === "float")
    return `color_to_value(${expr})`;
  if (from === "float")
    return `vec3f(${expr})`;
  return expr;
}
var F = (d, requiresLink = false) => ({ type: "float", default: d, requiresLink });
var C = (d = [1, 1, 1], requiresLink = false) => ({
  type: "color",
  default: d,
  requiresLink
});
var V = (d = [0, 0, 0], requiresLink = false) => ({
  type: "vector",
  default: d,
  requiresLink
});
var V4 = (d) => ({ type: "vec4", default: d });
var RAMP_INPUTS = {
  fac: F(0.5, true),
  pos0: F(0),
  color0: V4([0, 0, 0, 1]),
  pos1: F(1),
  color1: V4([1, 1, 1, 1])
};
var RAMP_OUTPUTS = { color: "color", alpha: "float", fac_out: "float" };
var RAMP_SELECT = { color: ".rgb", alpha: ".a", fac_out: ".r" };
var NODE_REGISTRY = {
  // ── Context inputs (template locals; no emission) ──
  texture: {
    inputs: {},
    outputs: { color: "color", alpha: "float" },
    contextOutputs: { color: "tex_color", alpha: "tex_s.a" }
  },
  geometry: {
    inputs: {},
    outputs: {
      normal: "vector",
      view: "vector",
      world_pos: "vector",
      rest_pos: "vector",
      uv: "vector",
      // Blender Texture Coordinate → Reflection (view ray mirrored on the normal);
      // drives env-tracking patterns like metal's voronoi sparkle.
      reflection: "vector"
    },
    contextOutputs: {
      normal: "n",
      view: "v",
      world_pos: "input.worldPos",
      rest_pos: "input.restPos",
      uv: "vec3f(input.uv, 0.0)",
      reflection: "reflect(-v, n)"
    }
  },
  // PMX material's diffuse color (the authored base tint). Multiply the diffuse texture
  // by this for the MMD-correct base — untextured materials carry their color here, so a
  // texture-only base would render them white.
  material_diffuse: {
    inputs: {},
    outputs: { color: "color" },
    contextOutputs: { color: "material.diffuseColor" }
  },
  // ── Literals as nodes (for editor ergonomics; inlined literals work too) ──
  value: { inputs: { value: F(0) }, outputs: { value: "float" }, emit: (a) => a.value },
  rgb: { inputs: { color: C() }, outputs: { color: "color" }, emit: (a) => a.color },
  // ── Color ──
  hue_sat: {
    inputs: { hue: F(0.5), saturation: F(1), value: F(1), fac: F(1), color: C([1, 1, 1], true) },
    outputs: { color: "color" },
    emit: (a) => `hue_sat(${a.hue}, ${a.saturation}, ${a.value}, ${a.fac}, ${a.color})`
  },
  bright_contrast: {
    inputs: { color: C([1, 1, 1], true), bright: F(0), contrast: F(0) },
    outputs: { color: "color" },
    emit: (a) => `bright_contrast(${a.color}, ${a.bright}, ${a.contrast})`
  },
  invert: {
    inputs: { fac: F(1), color: C([1, 1, 1], true) },
    outputs: { color: "color" },
    emit: (a) => `invert(${a.fac}, ${a.color})`
  },
  ramp_constant: {
    inputs: RAMP_INPUTS,
    outputs: RAMP_OUTPUTS,
    outputSelect: RAMP_SELECT,
    emit: (a) => `ramp_constant(${a.fac}, ${a.pos0}, ${a.color0}, ${a.pos1}, ${a.color1})`
  },
  ramp_linear: {
    inputs: RAMP_INPUTS,
    outputs: RAMP_OUTPUTS,
    outputSelect: RAMP_SELECT,
    emit: (a) => `ramp_linear(${a.fac}, ${a.pos0}, ${a.color0}, ${a.pos1}, ${a.color1})`
  },
  ramp_cardinal: {
    inputs: RAMP_INPUTS,
    outputs: RAMP_OUTPUTS,
    outputSelect: RAMP_SELECT,
    emit: (a) => `ramp_cardinal(${a.fac}, ${a.pos0}, ${a.color0}, ${a.pos1}, ${a.color1})`
  },
  ramp_constant_aa: {
    inputs: { fac: F(0.5, true), edge: F(0.5), color0: V4([0, 0, 0, 1]), color1: V4([1, 1, 1, 1]) },
    outputs: RAMP_OUTPUTS,
    outputSelect: RAMP_SELECT,
    emit: (a) => `ramp_constant_edge_aa(${a.fac}, ${a.edge}, ${a.color0}, ${a.color1})`
  },
  // Blender ColorRamp LINEAR with 3 stops black→white→black (triangular peak at 0.5).
  // The only >2-stop ramp the presets use; folded to closed form like the hand port.
  ramp_tri: {
    inputs: { fac: F(0.5, true) },
    outputs: { value: "float" },
    emit: (a) => `1.0 - abs(2.0 * ${a.fac} - 1.0)`
  },
  // ── Math (enum op in type string) ──
  "math/add": { inputs: { a: F(0), b: F(0) }, outputs: { value: "float" }, emit: (a) => `math_add(${a.a}, ${a.b})` },
  "math/multiply": {
    inputs: { a: F(0), b: F(0) },
    outputs: { value: "float" },
    emit: (a) => `math_multiply(${a.a}, ${a.b})`
  },
  "math/power": {
    inputs: { a: F(0), b: F(1) },
    outputs: { value: "float" },
    emit: (a) => `math_power(${a.a}, ${a.b})`
  },
  "math/greater_than": {
    inputs: { a: F(0), b: F(0.5) },
    outputs: { value: "float" },
    emit: (a) => `math_greater_than(${a.a}, ${a.b})`
  },
  "math/clamp01": { inputs: { a: F(0) }, outputs: { value: "float" }, emit: (a) => `saturate(${a.a})` },
  // ── Mix (blend type in type string) ──
  "mix/blend": {
    inputs: { fac: F(0.5), a: C([1, 1, 1], true), b: C() },
    outputs: { color: "color" },
    emit: (a) => `mix_blend(${a.fac}, ${a.a}, ${a.b})`
  },
  "mix/overlay": {
    inputs: { fac: F(0.5), a: C([1, 1, 1], true), b: C() },
    outputs: { color: "color" },
    emit: (a) => `mix_overlay(${a.fac}, ${a.a}, ${a.b})`
  },
  "mix/multiply": {
    inputs: { fac: F(0.5), a: C([1, 1, 1], true), b: C() },
    outputs: { color: "color" },
    emit: (a) => `mix_multiply(${a.fac}, ${a.a}, ${a.b})`
  },
  "mix/lighten": {
    inputs: { fac: F(0.5), a: C([1, 1, 1], true), b: C() },
    outputs: { color: "color" },
    emit: (a) => `mix_lighten(${a.fac}, ${a.a}, ${a.b})`
  },
  "mix/linear_light": {
    inputs: { fac: F(0.5), a: C([1, 1, 1], true), b: C() },
    outputs: { color: "color" },
    emit: (a) => `mix_linear_light(${a.fac}, ${a.a}, ${a.b})`
  },
  // Emission-add: color + scalar-gated emission. Stand-in for Blender's
  // Emission → Add Shader pair in the ShaderToRGB era (see hair's bright-tex gate).
  "mix/add_emit": {
    inputs: { a: C([0, 0, 0], true), b: F(0) },
    outputs: { color: "color" },
    emit: (a) => `${a.a} + vec3f(${a.b})`
  },
  // Blender Emission shader: color × strength. In the ShaderToRGB-era ports the
  // emission result feeds a Mix Shader directly as radiance. Color may be a literal
  // (body's rim tints) or linked.
  emission: {
    inputs: { color: C([1, 1, 1]), strength: F(1) },
    outputs: { color: "color" },
    emit: (a) => `${a.color} * ${a.strength}`
  },
  // Blender Add Shader — radiance sum of two evaluated shading results.
  add_shader: {
    inputs: { a: C([0, 0, 0], true), b: C([0, 0, 0], true) },
    outputs: { color: "color" },
    emit: (a) => `${a.a} + ${a.b}`
  },
  // Mix Shader — plain lerp between two evaluated shading results.
  mix_shader: {
    inputs: { fac: F(0.5), a: C([0, 0, 0], true), b: C([0, 0, 0]) },
    outputs: { color: "color" },
    emit: (a) => `mix(${a.a}, ${a.b}, ${a.fac})`
  },
  // ── View-dependent scalars ──
  fresnel: { inputs: { ior: F(1.45) }, outputs: { value: "float" }, emit: (a) => `fresnel(${a.ior}, n, v)` },
  "layer_weight/fresnel": {
    inputs: { blend: F(0.5) },
    outputs: { value: "float" },
    emit: (a) => `layer_weight_fresnel(${a.blend}, n, v)`
  },
  "layer_weight/facing": {
    inputs: { blend: F(0.5) },
    outputs: { value: "float" },
    emit: (a) => `layer_weight_facing(${a.blend}, n, v)`
  },
  // ── Lighting capture ──
  shader_to_rgb_diffuse: {
    inputs: {},
    outputs: { value: "float" },
    emit: () => `shader_to_rgb_diffuse(n, l, sun, amb, shadow)`
  },
  // ── Vector ──
  separate_xyz: {
    inputs: { vector: V([0, 0, 0], true) },
    outputs: { x: "float", y: "float", z: "float" },
    outputSelect: { x: ".x", y: ".y", z: ".z" },
    emit: (a) => a.vector
  },
  vect_cross: {
    // b may be a literal constant (metal crosses the reflection dir with (0,1,0)).
    inputs: { a: V([0, 0, 0], true), b: V([0, 1, 0]) },
    outputs: { vector: "vector" },
    emit: (a) => `vect_math_cross(${a.a}, ${a.b})`
  },
  mapping: {
    inputs: { vector: V([0, 0, 0], true), loc: V([0, 0, 0]), rot: V([0, 0, 0]), scl: V([1, 1, 1]) },
    outputs: { vector: "vector" },
    emit: (a) => `mapping_point(${a.vector}, ${a.loc}, ${a.rot}, ${a.scl})`
  },
  bump: {
    // Screen-space bump; world position comes from context (matches bump_lh's port).
    inputs: { strength: F(0.1), height: F(0, true), normal: V([0, 0, 0], true) },
    outputs: { vector: "vector" },
    emit: (a) => `bump_lh(${a.strength}, ${a.height}, ${a.normal}, input.worldPos)`
  },
  // ── Procedural textures ──
  tex_noise: {
    inputs: { vector: V([0, 0, 0], true), scale: F(5), detail: F(2), roughness: F(0.5), distortion: F(0) },
    outputs: { value: "float" },
    emit: (a) => `tex_noise(${a.vector}, ${a.scale}, ${a.detail}, ${a.roughness}, ${a.distortion})`
  },
  tex_gradient: {
    inputs: { vector: V([0, 0, 0], true) },
    outputs: { value: "float" },
    emit: (a) => `tex_gradient_linear(${a.vector})`
  },
  "tex_voronoi/f1": {
    inputs: { vector: V([0, 0, 0], true), scale: F(5) },
    outputs: { value: "float" },
    emit: (a) => `tex_voronoi_f1(${a.vector}, ${a.scale})`
  },
  "tex_voronoi/color": {
    inputs: { vector: V([0, 0, 0], true), scale: F(5) },
    outputs: { color: "color" },
    emit: (a) => `tex_voronoi_color(${a.vector}, ${a.scale})`
  },
  // ── Principled BSDF (frozen 3.6 legacy-EEVEE semantics: eval_principled port) ──
  // normal defaults to the template's shading normal; link a bump/normal_map chain
  // to perturb it (body/cloth_rough noise bump).
  principled: {
    inputs: {
      base: C([0.8, 0.8, 0.8], true),
      metallic: F(0),
      specular: F(0.5),
      roughness: F(0.5),
      spec_clamp: F(1e30),
      sheen: F(0),
      sheen_tint: F(0),
      normal: { type: "vector", contextDefault: "n" }
    },
    outputs: { color: "color" },
    emit: (a) => `eval_principled(PrincipledIn(${a.base}, ${a.metallic}, ${a.specular}, ${a.roughness}, ${a.spec_clamp}, ${a.sheen}, ${a.sheen_tint}), ${a.normal}, l, v, sun, amb, shadow)`
  }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/materials/nodes.js
var NODES_WGSL = (
  /* wgsl */
  `

// Baked 64\xD764 rgba8unorm combined BRDF LUT \u2014 created once at engine init by dfg_lut.ts.
//   .rg = split-sum DFG (Karis: tint = f0\xB7x + f90\xB7y)  \u2192 F_brdf_*_scatter
//   .ba = Heitz 2016 LTC magnitude (ltc_mag_ggx)       \u2192 ltc_brdf_scale_from_lut
// Paired with group(0) binding(2) diffuseSampler (linear filter). Sample once per
// fragment via brdf_lut_sample() \u2014 callers feed .rg and the whole vec4 into the
// helpers below, halving LUT taps on the default Principled path.
@group(0) @binding(9) var brdfLut: texture_2d<f32>;

// \u2500\u2500\u2500 RGB \u2194 HSV \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn rgb_to_hsv(rgb: vec3f) -> vec3f {
  let c_max = max(rgb.r, max(rgb.g, rgb.b));
  let c_min = min(rgb.r, min(rgb.g, rgb.b));
  let delta = c_max - c_min;

  var h = 0.0;
  if (delta > 1e-6) {
    if (c_max == rgb.r) {
      h = (rgb.g - rgb.b) / delta;
      if (h < 0.0) { h += 6.0; }
    } else if (c_max == rgb.g) {
      h = 2.0 + (rgb.b - rgb.r) / delta;
    } else {
      h = 4.0 + (rgb.r - rgb.g) / delta;
    }
    h /= 6.0;
  }
  let s = select(0.0, delta / c_max, c_max > 1e-6);
  return vec3f(h, s, c_max);
}

fn hsv_to_rgb(hsv: vec3f) -> vec3f {
  let h = hsv.x;
  let s = hsv.y;
  let v = hsv.z;
  if (s < 1e-6) { return vec3f(v); }

  let hh = fract(h) * 6.0;
  let sector = u32(hh);
  let f = hh - f32(sector);
  let p = v * (1.0 - s);
  let q = v * (1.0 - s * f);
  let t = v * (1.0 - s * (1.0 - f));

  switch (sector) {
    case 0u: { return vec3f(v, t, p); }
    case 1u: { return vec3f(q, v, p); }
    case 2u: { return vec3f(p, v, t); }
    case 3u: { return vec3f(p, q, v); }
    case 4u: { return vec3f(t, p, v); }
    default: { return vec3f(v, p, q); }
  }
}

// \u2500\u2500\u2500 HUE_SAT node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn hue_sat(hue: f32, saturation: f32, value: f32, fac: f32, color: vec3f) -> vec3f {
  var hsv = rgb_to_hsv(color);
  hsv.x = fract(hsv.x + hue - 0.5);
  hsv.y = clamp(hsv.y * saturation, 0.0, 1.0);
  hsv.z *= value;
  return mix(color, hsv_to_rgb(hsv), fac);
}

// hue_sat specialization for hue=0.5 (identity hue shift \u2014 fract(h + 0.5 - 0.5) = h).
// Branchless equivalent that skips the rgb_to_hsv \u2192 hsv_to_rgb roundtrip: WebKit's
// Metal backend serializes the 3-way if chain in rgb_to_hsv and the 6-way switch in
// hsv_to_rgb, where this form compiles to linear SIMD ops + a single select.
fn hue_sat_id(saturation: f32, value: f32, fac: f32, color: vec3f) -> vec3f {
  let m = max(max(color.r, color.g), color.b);
  let n = min(min(color.r, color.g), color.b);
  // Unclamped (sat*old_s \u2264 1): reproj = mix(vec3f(m), color, saturation).
  // Clamped (saturated to 1):   reproj = (color - n) * m / (m - n).
  let range = max(m - n, 1e-6);
  let unclamped = mix(vec3f(m), color, saturation);
  let clamped = (color - vec3f(n)) * m / range;
  let needs_clamp = (m - n) * saturation >= m;
  let reproj = select(unclamped, clamped, needs_clamp);
  return mix(color, reproj * value, fac);
}

// \u2500\u2500\u2500 BRIGHTCONTRAST node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn bright_contrast(color: vec3f, bright: f32, contrast: f32) -> vec3f {
  let a = 1.0 + contrast;
  let b = bright - contrast * 0.5;
  return max(vec3f(0.0), color * a + vec3f(b));
}

// \u2500\u2500\u2500 INVERT node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn invert(fac: f32, color: vec3f) -> vec3f {
  return mix(color, vec3f(1.0) - color, fac);
}

fn invert_f(fac: f32, val: f32) -> f32 {
  return mix(val, 1.0 - val, fac);
}

// \u2500\u2500\u2500 Color ramp (VALTORGB) \u2014 2-stop variants \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// All 7 presets use exclusively 2-stop ramps.

fn ramp_constant(f: f32, p0: f32, c0: vec4f, p1: f32, c1: vec4f) -> vec4f {
  return select(c0, c1, f >= p1);
}

// CONSTANT ramp with screen-space edge AA \u2014 kills sparkle where fwidth(f) straddles a hard step (NPR terminator)
fn ramp_constant_edge_aa(f: f32, edge: f32, c0: vec4f, c1: vec4f) -> vec4f {
  let w = max(fwidth(f) * 1.75, 6e-6);
  let t = smoothstep(edge - w, edge + w, f);
  return mix(c0, c1, t);
}

fn ramp_linear(f: f32, p0: f32, c0: vec4f, p1: f32, c1: vec4f) -> vec4f {
  let t = saturate((f - p0) / max(p1 - p0, 1e-6));
  return mix(c0, c1, t);
}

fn ramp_cardinal(f: f32, p0: f32, c0: vec4f, p1: f32, c1: vec4f) -> vec4f {
  // cardinal spline with 2 stops degrades to smoothstep
  let t = saturate((f - p0) / max(p1 - p0, 1e-6));
  let ss = t * t * (3.0 - 2.0 * t);
  return mix(c0, c1, ss);
}

// \u2500\u2500\u2500 MATH node operations \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn math_add(a: f32, b: f32) -> f32 { return a + b; }
fn math_multiply(a: f32, b: f32) -> f32 { return a * b; }
fn math_power(a: f32, b: f32) -> f32 { return pow(max(a, 0.0), b); }
fn math_greater_than(a: f32, b: f32) -> f32 { return select(0.0, 1.0, a > b); }

// Blender's implicit Color \u2192 Float socket conversion uses BT.601 grayscale
// (rgb_to_grayscale in blenkernel/intern/node.cc). When a material graph plugs a
// Color output into a Math node's Value input, this is the scalar it actually sees.
fn color_to_value(c: vec3f) -> f32 {
  return 0.299 * c.r + 0.587 * c.g + 0.114 * c.b;
}

// \u2500\u2500\u2500 MIX node (blend_type variants) \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn mix_blend(fac: f32, a: vec3f, b: vec3f) -> vec3f {
  return mix(a, b, fac);
}

fn mix_overlay(fac: f32, a: vec3f, b: vec3f) -> vec3f {
  let lo = 2.0 * a * b;
  let hi = vec3f(1.0) - 2.0 * (vec3f(1.0) - a) * (vec3f(1.0) - b);
  let overlay = select(hi, lo, a < vec3f(0.5));
  return mix(a, overlay, fac);
}

fn mix_multiply(fac: f32, a: vec3f, b: vec3f) -> vec3f {
  return mix(a, a * b, fac);
}

fn mix_lighten(fac: f32, a: vec3f, b: vec3f) -> vec3f {
  return mix(a, max(a, b), fac);
}

// Blender Mix (Color) blend LINEAR_LIGHT: result = mix(A, A + 2*B - 1, Fac)
fn mix_linear_light(fac: f32, a: vec3f, b: vec3f) -> vec3f {
  return mix(a, a + 2.0 * b - vec3f(1.0), fac);
}

// Luminance for Shader\u2192RGB scalar gates (linear RGB, Rec.709 weights)
fn luminance_rec709_linear(c: vec3f) -> f32 {
  return dot(max(c, vec3f(0.0)), vec3f(0.2126, 0.7152, 0.0722));
}

// \u2500\u2500\u2500 FRESNEL node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Schlick approximation matching Blender's Fresnel node

fn fresnel(ior: f32, n: vec3f, v: vec3f) -> f32 {
  let r = (ior - 1.0) / (ior + 1.0);
  let f0 = r * r;
  let cos_theta = clamp(dot(n, v), 0.0, 1.0);
  let m = 1.0 - cos_theta;
  let m2 = m * m;
  let m5 = m2 * m2 * m;
  return f0 + (1.0 - f0) * m5;
}

// \u2500\u2500\u2500 LAYER_WEIGHT node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn layer_weight_fresnel(blend: f32, n: vec3f, v: vec3f) -> f32 {
  let eta = max(1.0 - blend, 1e-4);
  let r = (1.0 - eta) / (1.0 + eta);
  let f0 = r * r;
  let cos_theta = clamp(abs(dot(n, v)), 0.0, 1.0);
  let m = 1.0 - cos_theta;
  let m2 = m * m;
  let m5 = m2 * m2 * m;
  return f0 + (1.0 - f0) * m5;
}

fn layer_weight_facing(blend: f32, n: vec3f, v: vec3f) -> f32 {
  var facing = abs(dot(n, v));
  let b = clamp(blend, 0.0, 0.99999);
  if (b != 0.5) {
    let exponent = select(2.0 * b, 0.5 / (1.0 - b), b >= 0.5);
    facing = pow(facing, exponent);
  }
  return 1.0 - facing;
}

// \u2500\u2500\u2500 SHADER_TO_RGB (white DiffuseBSDF) \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Eevee captures lit diffuse: (albedo/\u03C0)*sun*N\xB7L*shadow + ambient (linear). Albedo=1.
// Matches default.ts direct term scale so VALTORGB thresholds from Blender JSON stay valid.

fn shader_to_rgb_diffuse(n: vec3f, l: vec3f, sun_rgb: vec3f, ambient_rgb: vec3f, shadow: f32) -> f32 {
  const PI_S: f32 = 3.141592653589793;
  let ndotl = max(dot(n, l), 0.0);
  let rgb = sun_rgb * (ndotl * shadow / PI_S) + ambient_rgb;
  return luminance_rec709_linear(rgb);
}

// \u2500\u2500\u2500 BUMP node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Screen-space bump from a scalar height field. Needs dFdx/dFdy which
// WGSL provides as dpdx/dpdy.

fn bump(strength: f32, height: f32, normal: vec3f, world_pos: vec3f) -> vec3f {
  let dhdx = dpdx(height);
  let dhdy = dpdy(height);
  let dpdx_pos = dpdx(world_pos);
  let dpdy_pos = dpdy(world_pos);
  let perturbed = normalize(normal) - strength * (dhdx * normalize(cross(dpdy_pos, normal)) + dhdy * normalize(cross(normal, dpdx_pos)));
  return normalize(perturbed);
}

// LH engine + WebGPU fragment Y: flip dhdy contribution so height peaks read as outward bumps vs Blender reference
fn bump_lh(strength: f32, height: f32, normal: vec3f, world_pos: vec3f) -> vec3f {
  let dhdx = dpdx(height);
  let dhdy = dpdy(height);
  let dpdx_pos = dpdx(world_pos);
  let dpdy_pos = dpdy(world_pos);
  let perturbed = normalize(normal) - strength * (dhdx * normalize(cross(dpdy_pos, normal)) - dhdy * normalize(cross(normal, dpdx_pos)));
  return normalize(perturbed);
}

// \u2500\u2500\u2500 NOISE texture (Perlin-style) \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Simplified gradient noise matching Blender's default noise output.

// PCG-style integer hash. Replaces the classic 'fract(sin(q) * LARGE)' trick because
// WebKit's Metal backend compiles 'sin' to a full transcendental op (slow), while
// Safari's Apple-GPU scalar ALU handles int muls/xors near free. Inputs arrive as
// integer-valued floats (floor(p) + unit offsets) from _noise3, so vec3i cast is exact.
fn _hash33(p: vec3f) -> vec3f {
  var h = vec3u(vec3i(p) + vec3i(32768));
  h = h * vec3u(1664525u, 1013904223u, 2654435761u);
  h = (h.yzx ^ h) * vec3u(2246822519u, 3266489917u, 668265263u);
  h = h ^ (h >> vec3u(16u));
  // Mask to 24 bits \u2014 above that f32 loses precision on the u32\u2192f32 convert.
  let hm = h & vec3u(16777215u);
  return vec3f(hm) * (2.0 / 16777216.0) - 1.0;
}

fn _noise3(p: vec3f) -> f32 {
  let i = floor(p);
  let f = fract(p);
  let u = f * f * (3.0 - 2.0 * f);

  return mix(
    mix(
      mix(dot(_hash33(i + vec3f(0,0,0)), f - vec3f(0,0,0)),
          dot(_hash33(i + vec3f(1,0,0)), f - vec3f(1,0,0)), u.x),
      mix(dot(_hash33(i + vec3f(0,1,0)), f - vec3f(0,1,0)),
          dot(_hash33(i + vec3f(1,1,0)), f - vec3f(1,1,0)), u.x), u.y),
    mix(
      mix(dot(_hash33(i + vec3f(0,0,1)), f - vec3f(0,0,1)),
          dot(_hash33(i + vec3f(1,0,1)), f - vec3f(1,0,1)), u.x),
      mix(dot(_hash33(i + vec3f(0,1,1)), f - vec3f(0,1,1)),
          dot(_hash33(i + vec3f(1,1,1)), f - vec3f(1,1,1)), u.x), u.y),
    u.z);
}

fn tex_noise(p: vec3f, scale: f32, detail: f32, roughness: f32, distortion: f32) -> f32 {
  var q = p;
  if (abs(distortion) > 1e-6) {
    let w = _noise3(p * scale * 1.37 + vec3f(2.31, 5.17, 8.09));
    q = p + (w * 2.0 - 1.0) * distortion;
  }
  let coords = q * scale;
  var value = 0.0;
  var amplitude = 1.0;
  var frequency = 1.0;
  var total_amp = 0.0;
  let octaves = i32(clamp(detail, 0.0, 15.0)) + 1;
  for (var i = 0; i < octaves; i++) {
    value += amplitude * _noise3(coords * frequency);
    total_amp += amplitude;
    amplitude *= roughness;
    frequency *= 2.0;
  }
  return value / max(total_amp, 1e-6) * 0.5 + 0.5;
}

// tex_noise specialization: detail=2.0 (3 octaves), roughness=0.5, distortion=0.
// WebKit can't unroll tex_noise's for-loop because 'octaves' is a runtime value;
// this variant is fully unrolled with constants folded (total_amp = 1.75).
fn tex_noise_d2(p: vec3f, scale: f32) -> f32 {
  let c = p * scale;
  let v = _noise3(c) + 0.5 * _noise3(c * 2.0) + 0.25 * _noise3(c * 4.0);
  return v * (1.0 / 1.75) * 0.5 + 0.5;
}

// \u2500\u2500\u2500 TEX_GRADIENT (linear) \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Used by Stockings preset. Maps the input vector's X to a 0\u20131 gradient.

fn tex_gradient_linear(uv: vec3f) -> f32 {
  return clamp(uv.x, 0.0, 1.0);
}

// \u2500\u2500\u2500 TEX_VORONOI \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// 3D F1 voronoi. _f1 returns Distance; _color returns per-cell hash color
// (matches Blender voronoi.cc: outColor = hash_int3_to_float3(cell + targetOffset)).

fn tex_voronoi_f1(p: vec3f, scale: f32) -> f32 {
  let coords = p * scale;
  let i = floor(coords);
  let f = fract(coords);
  var min_dist = 1e10;
  for (var z = -1; z <= 1; z++) {
    for (var y = -1; y <= 1; y++) {
      for (var x = -1; x <= 1; x++) {
        let neighbor = vec3f(f32(x), f32(y), f32(z));
        let point = _hash33(i + neighbor) * 0.5 + 0.5;
        let diff = neighbor + point - f;
        min_dist = min(min_dist, dot(diff, diff));
      }
    }
  }
  return sqrt(min_dist);
}

// The per-cell jitter hash IS the Color output in Blender \u2014 reuse the same hash
// tap for jitter + color instead of computing two.
fn tex_voronoi_color(p: vec3f, scale: f32) -> vec3f {
  let coords = p * scale;
  let i = floor(coords);
  let f = fract(coords);
  var min_dist = 1e10;
  var min_hash = vec3f(0.5);
  for (var z = -1; z <= 1; z++) {
    for (var y = -1; y <= 1; y++) {
      for (var x = -1; x <= 1; x++) {
        let neighbor = vec3f(f32(x), f32(y), f32(z));
        let h = _hash33(i + neighbor) * 0.5 + 0.5;
        let diff = neighbor + h - f;
        let d = dot(diff, diff);
        if (d < min_dist) {
          min_dist = d;
          min_hash = h;
        }
      }
    }
  }
  return min_hash;
}

// \u2500\u2500\u2500 SEPXYZ node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn separate_xyz(v: vec3f) -> vec3f { return v; }

// \u2500\u2500\u2500 VECT_MATH (cross product) \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500

fn vect_math_cross(a: vec3f, b: vec3f) -> vec3f { return cross(a, b); }

// \u2500\u2500\u2500 MAPPING node \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Point-type mapping: scale, rotate (euler XYZ), translate.

fn mapping_point(v: vec3f, loc: vec3f, rot: vec3f, scl: vec3f) -> vec3f {
  var p = v * scl;
  // simplified: skip rotation when all angles are zero (common case)
  if (abs(rot.x) + abs(rot.y) + abs(rot.z) > 1e-6) {
    let cx = cos(rot.x); let sx = sin(rot.x);
    let cy = cos(rot.y); let sy = sin(rot.y);
    let cz = cos(rot.z); let sz = sin(rot.z);
    let rx = vec3f(p.x, cx*p.y - sx*p.z, sx*p.y + cx*p.z);
    let ry = vec3f(cy*rx.x + sy*rx.z, rx.y, -sy*rx.x + cy*rx.z);
    p = vec3f(cz*ry.x - sz*ry.y, sz*ry.x + cz*ry.y, ry.z);
  }
  return p + loc;
}

// \u2500\u2500\u2500 NORMAL_MAP node (tangent-space) \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Applies a tangent-space normal map. Requires TBN from vertex stage.

fn normal_map(strength: f32, map_color: vec3f, normal: vec3f, tangent: vec3f, bitangent: vec3f) -> vec3f {
  let ts = map_color * 2.0 - 1.0;
  let perturbed = normalize(tangent * ts.x + bitangent * ts.y + normal * ts.z);
  return normalize(mix(normal, perturbed, strength));
}

// \u2500\u2500\u2500 EEVEE Principled BSDF primitives \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Ports from Blender 3.6 source/blender/draw/engines/eevee/shaders/
//   bsdf_common_lib.glsl + gpu_shader_material_principled.glsl.
// Usage pattern (see material shaders): direct spec = bsdf_ggx \xD7 sun \xD7 shadow
// (NL baked in, no F yet); ambient spec = probe_radiance; tint both with
// reflection_color = F_brdf_multi_scatter(f0, f90, split_sum) AFTER summing.

const EEVEE_PI: f32 = 3.141592653589793;

// Fused analytic GGX specular (direct lights). Returns BRDF \xD7 NL.
// 4\xB7NL\xB7NV is cancelled via G1_Smith reciprocal form \u2014 see bsdf_common_lib.glsl:115.
// Caller passes NL, NV (already computed for diffuse + brdf_lut_sample) so WebKit
// can reuse them instead of recomputing dot products across the function boundary.
fn bsdf_ggx(N: vec3f, L: vec3f, V: vec3f, NL_in: f32, NV_in: f32, roughness: f32) -> f32 {
  let a = max(roughness, 1e-4);
  let a2 = a * a;
  let H = normalize(L + V);
  let NH = max(dot(N, H), 1e-8);
  let NL = max(NL_in, 1e-8);
  let NV = max(NV_in, 1e-8);
  // G1_Smith_GGX_opti reciprocal form \u2014 denominator piece only.
  let G1L = NL + sqrt(NL * (NL - NL * a2) + a2);
  let G1V = NV + sqrt(NV * (NV - NV * a2) + a2);
  let G = G1L * G1V;
  // D_ggx_opti = pi * denom\xB2 \u2014 reciprocal D \xD7 a\xB2.
  let tmp = (NH * a2 - NH) * NH + 1.0;
  let D_opti = EEVEE_PI * tmp * tmp;
  return NL * a2 / (D_opti * G);
}

// Split-sum DFG LUT \u2014 Karis 2013 curve fit stand-in for the 64\xD764 baked LUT.
// Returns (lut.x, lut.y) in Blender convention: tint = f0\xB7lut.x + f90\xB7lut.y.
fn brdf_lut_approx(NV: f32, roughness: f32) -> vec2f {
  let c0 = vec4f(-1.0, -0.0275, -0.572, 0.022);
  let c1 = vec4f(1.0, 0.0425, 1.04, -0.04);
  let r = roughness * c0 + c1;
  let a004 = min(r.x * r.x, exp2(-9.28 * NV)) * r.x + r.y;
  return vec2f(-1.04, 1.04) * a004 + r.zw;
}

// Baked combined BRDF LUT \u2014 exact port of Blender bsdf_lut_frag.glsl packed with
// ltc_mag_ggx from eevee_lut.c. Single sample returns DFG (.rg) and LTC mag (.ba).
// Addressed as Blender's common_utiltex_lib.glsl:lut_coords:
//   coords = (roughness, sqrt(1 - NV)), then half-texel bias for filtering.
// Requires group(0) binding(9) brdfLut + binding(2) diffuseSampler in the host shader.
fn brdf_lut_sample(NV: f32, roughness: f32) -> vec4f {
  let LUT_SIZE: f32 = 64.0;
  var uv = vec2f(saturate(roughness), sqrt(saturate(1.0 - NV)));
  uv = uv * ((LUT_SIZE - 1.0) / LUT_SIZE) + 0.5 / LUT_SIZE;
  return textureSampleLevel(brdfLut, diffuseSampler, uv, 0.0);
}

fn F_brdf_single_scatter(f0: vec3f, f90: vec3f, lut: vec2f) -> vec3f {
  return lut.y * f90 + lut.x * f0;
}

// Fdez-Ag\xFCera 2019 multi-scatter compensation (EEVEE do_multiscatter=1).
fn F_brdf_multi_scatter(f0: vec3f, f90: vec3f, lut: vec2f) -> vec3f {
  let FssEss = lut.y * f90 + lut.x * f0;
  let Ess = lut.x + lut.y;
  let Ems = 1.0 - Ess;
  let Favg = f0 + (1.0 - f0) / 21.0;
  let Fms = FssEss * Favg / (1.0 - (1.0 - Ess) * Favg);
  return FssEss + Fms * Ems;
}

// EEVEE direct-specular energy compensation factor \u2014 closure_eval_glossy_lib.glsl:79-81:
//   ltc_brdf_scale = (ltc.x + ltc.y) / (split_sum.x + split_sum.y)
// Blender evaluates direct lights via LTC (Heitz 2016) but indirect via split-sum;
// direct radiance is rescaled so total-energy matches the split-sum LUT.
// Takes a pre-sampled vec4f from brdf_lut_sample() to share the fetch with
// F_brdf_multi_scatter on the same fragment.
fn ltc_brdf_scale_from_lut(lut: vec4f) -> f32 {
  return (lut.z + lut.w) / max(lut.x + lut.y, 1e-6);
}

// Luminance-normalized hue extraction \u2014 Blender tint_from_color (isolates hue+sat).
fn tint_from_color(color: vec3f) -> vec3f {
  let lum = dot(color, vec3f(0.3, 0.6, 0.1));
  return select(vec3f(1.0), color / lum, lum > 0.0);
}

// \u2500\u2500\u2500 Principled sheen (gpu_shader_material_principled.glsl:8-14) \u2500\u2500\u2500\u2500
// Empirical NV-only curve that approximates grazing retroreflection on cloth/velvet.
// Scales the sheen layer's diffuse contribution; no sheen call site has sheen=0
// shortcut because the multiplier is tiny at normal view angles anyway.
fn principled_sheen(NV: f32) -> f32 {
  let f = 1.0 - NV;
  return f * f * f * 0.077 + f * 0.01 + 0.00026;
}

// \u2500\u2500\u2500 Principled BSDF eval \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
// Shared EEVEE Principled path used by every material in the engine \u2014 metallic,
// dielectric, and sheen variants all fold into these ~15 lines via the struct
// fields. NPR materials still compute a separate toon/rim/warm stack on top and
// mix(npr_stack, eval_principled(...), fac); see body.ts / face.ts / etc.
//
// Field conventions:
//   base           \u2014 diffuse albedo. Mixed into f0 only when metallic > 0.
//   metallic       \u2014 0 = dielectric (f0 from specular), 1 = pure metal (f0 = base).
//   specular       \u2014 Principled Specular input (0.5 default \u2192 f0 = 0.04). sqrt for f90.
//   roughness      \u2014 GGX roughness; drives BRDF LUT coord + bsdf_ggx.
//   spec_clamp     \u2014 EEVEE Light Clamp equivalent. Caps firefly spec from noise-bumped
//                    NDF aliasing (Blender hides this via TAA which we don't have).
//                    Pass 1e30 (effectively disabled) for materials that don't bump.
//   sheen          \u2014 0 disables. Scales the sheen diffuse add; cloth/stockings use ~0.7.
//   sheen_tint     \u2014 0 = white sheen, 1 = fully tinted by base. Multiplied by sheen,
//                    so value is don't-care when sheen=0.
struct PrincipledIn {
  base: vec3f,
  metallic: f32,
  specular: f32,
  roughness: f32,
  spec_clamp: f32,
  sheen: f32,
  sheen_tint: f32,
};

fn eval_principled(
  p: PrincipledIn,
  N: vec3f, L: vec3f, V: vec3f,
  sun_rgb: vec3f, amb_rgb: vec3f, shadow: f32
) -> vec3f {
  let NL = max(dot(N, L), 0.0);
  let NV = max(dot(N, V), 1e-4);

  // f0/f90 per gpu_shader_material_principled.glsl. specular_tint=0 is assumed
  // (all presets in this engine use the default white dielectric tint).
  let dielectric_f0 = vec3f(0.08 * p.specular);
  let f0 = mix(dielectric_f0, p.base, p.metallic);
  let f90 = mix(f0, vec3f(1.0), sqrt(p.specular));

  // Single LUT tap feeds both F_brdf_multi_scatter (split-sum DFG) and
  // ltc_brdf_scale_from_lut (LTC mag in .ba). See nodes.ts brdf_lut_sample.
  let lut = brdf_lut_sample(NV, p.roughness);
  let reflection_color = F_brdf_multi_scatter(f0, f90, lut.xy);

  // Direct glossy \u2014 bsdf_ggx already includes NL; no F applied here (tinted after
  // accum with reflection_color). ltc_brdf_scale rescales direct to match the
  // split-sum indirect path, matching EEVEE closure_eval_glossy_lib behavior.
  let spec_direct_raw = bsdf_ggx(N, L, V, NL, NV, p.roughness)
                       * sun_rgb * shadow * ltc_brdf_scale_from_lut(lut);
  let spec_direct = min(spec_direct_raw, vec3f(p.spec_clamp));
  let spec_indirect = amb_rgb;
  let spec_radiance = (spec_direct + spec_indirect) * reflection_color;

  // Sheen add \u2014 when p.sheen=0 the whole term collapses, leaving diffuse_color=base.
  let base_tint = tint_from_color(p.base);
  let sheen_color = mix(vec3f(1.0), base_tint, p.sheen_tint);
  let diffuse_color = p.base + p.sheen * sheen_color * principled_sheen(NV);

  // diffuse_weight = (1-metallic). Indirect diffuse uses amb (L_w) with no \u03C0 factor
  // (probe_evaluate_world_diff returns SH-projected radiance, not cosine-convolved).
  let diffuse_weight = 1.0 - p.metallic;
  let diffuse_radiance = diffuse_color * (sun_rgb * NL * shadow / EEVEE_PI + amb_rgb) * diffuse_weight;

  return diffuse_radiance + spec_radiance;
}

`
);

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/shaders/materials/common.js
var COMMON_BINDINGS_WGSL = (
  /* wgsl */
  `

struct CameraUniforms {
  view: mat4x4f,
  projection: mat4x4f,
  viewPos: vec3f,
  _padding: f32,
};

struct Light {
  direction: vec4f,
  color: vec4f,
};

struct LightUniforms {
  ambientColor: vec4f,
  lights: array<Light, 4>,
};

// Per-material uniforms. Every material binds this layout even if it ignores fields;
// the engine keeps one bind group layout across all material pipelines. The PMX
// classic-material fields (ambient/specular/shininess) are carried for graph nodes that
// want them; most graphs read only diffuseColor + alpha.
struct MaterialUniforms {
  diffuseColor: vec3f,   // PMX diffuse rgb \u2014 the material_diffuse node reads this
  alpha: f32,            // 0 \u2192 discard; <1 \u2192 transparent draw call
  ambient: vec3f,        // PMX ambient rgb
  shininess: f32,        // PMX specular power
  specular: vec3f,       // PMX specular rgb
  sphereMode: f32,       // 0 none \xB7 1 multiply (sph) \xB7 2 add (spa)
  // Skeleton index of the \u982D (head) bone, or -1. Lets the eye shader gate
  // the post-alpha-eye stencil by camera-vs-face hemisphere.
  headBoneIndex: f32,
  _pad0: f32,
  _pad1: f32,
  _pad2: f32,
};

struct VertexOutput {
  @builtin(position) position: vec4f,
  @location(0) normal: vec3f,
  @location(1) uv: vec2f,
  @location(2) worldPos: vec3f,
  // Bind-pose object-space position (the raw pre-skin vertex attribute). Procedural
  // textures (noise bump, sparkle, Generated-coord gradients) key off this instead of
  // worldPos so the pattern rides with the surface \u2014 otherwise the mesh swims through a
  // world-static noise field under any skinning deformation or root (\u30BB\u30F3\u30BF\u30FC) motion.
  // At rest skinMats are identity so restPos == worldPos, which is why existing noise-
  // scale constants stay valid without retuning.
  @location(3) restPos: vec3f,
};

struct LightVP { viewProj: mat4x4f, };

@group(0) @binding(0) var<uniform> camera: CameraUniforms;
@group(0) @binding(1) var<uniform> light: LightUniforms;
@group(0) @binding(2) var diffuseSampler: sampler;
@group(0) @binding(3) var shadowMap: texture_depth_2d;
@group(0) @binding(4) var shadowSampler: sampler_comparison;
@group(0) @binding(5) var<uniform> lightVP: LightVP;
// binding(9) brdfLut is declared inside NODES_WGSL (nodes.ts).
@group(1) @binding(0) var<storage, read> skinMats: array<mat4x4f>;
@group(2) @binding(0) var diffuseTexture: texture_2d<f32>;
@group(2) @binding(1) var<uniform> material: MaterialUniforms;
// Reserved for future sphere/toon graph nodes; graphs that don't read them get the
// 1\xD71 white fallback bound here.
@group(2) @binding(2) var toonTexture: texture_2d<f32>;
@group(2) @binding(3) var sphereTexture: texture_2d<f32>;

// Four-bone blended normals can cancel to ~zero on physics-driven parts
// (opposing bone rotations at 50/50 weights) \u2014 normalize(0) is 0/0 = NaN,
// which poisons the whole shading stack and flashes through bloom. Fall
// back to up for degenerate normals instead.
fn safe_normal(nIn: vec3f) -> vec3f {
  let l2 = dot(nIn, nIn);
  if (l2 < 1e-12) { return vec3f(0.0, 1.0, 0.0); }
  return nIn * inverseSqrt(l2);
}

`
);
var SAMPLE_SHADOW_WGSL = (
  /* wgsl */
  `

fn sampleShadow(worldPos: vec3f, n: vec3f) -> f32 {
  if (dot(n, -light.lights[0].direction.xyz) <= 0.0) { return 0.0; }
  let biasedPos = worldPos + n * 0.08;
  let lclip = lightVP.viewProj * vec4f(biasedPos, 1.0);
  let ndc = lclip.xyz / max(lclip.w, 1e-6);
  let suv = vec2f(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
  let cmpZ = ndc.z - 0.001;
  let ts = 1.0 / 4096.0;
  let s00 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f(-ts, -ts), cmpZ);
  let s10 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f(0.0, -ts), cmpZ);
  let s20 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f( ts, -ts), cmpZ);
  let s01 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f(-ts, 0.0), cmpZ);
  let s11 = textureSampleCompareLevel(shadowMap, shadowSampler, suv, cmpZ);
  let s21 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f( ts, 0.0), cmpZ);
  let s02 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f(-ts,  ts), cmpZ);
  let s12 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f(0.0,  ts), cmpZ);
  let s22 = textureSampleCompareLevel(shadowMap, shadowSampler, suv + vec2f( ts,  ts), cmpZ);
  return (s00 + s10 + s20 + s01 + s11 + s21 + s02 + s12 + s22) * (1.0 / 9.0);
}

`
);
var COMMON_VS_WGSL = (
  /* wgsl */
  `

@vertex fn vs(
  @location(0) position: vec3f,
  @location(1) normal: vec3f,
  @location(2) uv: vec2f,
  @location(3) joints0: vec4<u32>,
  @location(4) weights0: vec4<f32>
) -> VertexOutput {
  var output: VertexOutput;
  let pos4 = vec4f(position, 1.0);
  let weightSum = weights0.x + weights0.y + weights0.z + weights0.w;
  let invWeightSum = select(1.0, 1.0 / weightSum, weightSum > 0.0001);
  let nw = select(vec4f(1.0, 0.0, 0.0, 0.0), weights0 * invWeightSum, weightSum > 0.0001);
  var skinnedPos = vec4f(0.0);
  var skinnedNrm = vec3f(0.0);
  for (var i = 0u; i < 4u; i++) {
    let m = skinMats[joints0[i]];
    let w = nw[i];
    skinnedPos += (m * pos4) * w;
    skinnedNrm += (mat3x3f(m[0].xyz, m[1].xyz, m[2].xyz) * normal) * w;
  }
  output.position = camera.projection * camera.view * vec4f(skinnedPos.xyz, 1.0);
  output.normal = skinnedNrm;
  output.uv = uv;
  output.worldPos = skinnedPos.xyz;
  output.restPos = position;
  return output;
}

`
);
var COMMON_FS_OUT_WGSL = (
  /* wgsl */
  `

struct FSOut {
  @location(0) color: vec4f,
  @location(1) mask: vec4f,
};

`
);
var COMMON_MATERIAL_PRELUDE_WGSL = COMMON_BINDINGS_WGSL + SAMPLE_SHADOW_WGSL + COMMON_VS_WGSL + COMMON_FS_OUT_WGSL;

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/slots.js
var HAIR_OVER_EYES_DECL = `override IS_OVER_EYES: bool = false;

`;
var HASHED_ALPHA_DECLS = `fn _hash3d_wm(a: vec3f) -> f32 {
  return _hash33(a).x * 0.5 + 0.5;
}
fn hashed_alpha_threshold(co: vec3f) -> f32 {
  let alphaHashScale: f32 = 1.0;
  let max_deriv = max(length(dpdx(co)), length(dpdy(co)));
  let pix_scale = 1.0 / max(alphaHashScale * max_deriv, 1e-6);
  let pix_scale_log = log2(pix_scale);
  let px_lo = exp2(floor(pix_scale_log));
  let px_hi = exp2(ceil(pix_scale_log));
  let a_lo = _hash3d_wm(floor(px_lo * co));
  let a_hi = _hash3d_wm(floor(px_hi * co));
  let fac = fract(pix_scale_log);
  let x = mix(a_lo, a_hi, fac);
  let a = min(fac, 1.0 - fac);
  let one_a = 1.0 - a;
  let denom = 1.0 / max(2.0 * a * one_a, 1e-6);
  let one_x = 1.0 - x;
  let case_lo = (x * x) * denom;
  let case_mid = (x - 0.5 * a) / max(one_a, 1e-6);
  let case_hi = 1.0 - (one_x * one_x) * denom;
  var threshold = select(case_hi, select(case_lo, case_mid, x >= a), x < one_a);
  return clamp(threshold, 1e-6, 1.0);
}

`;
var EYE_REAR_GATE = `
  if (material.headBoneIndex >= 0.0) {
    let hm = skinMats[u32(material.headBoneIndex)];
    let faceDir = -normalize(hm[2].xyz);
    if (dot(faceDir, v) < -0.15) { discard; }
  }
`;
var STYLE_UNIFORMS_WGSL = `struct StyleUniforms { p: array<vec4f, 16> };
@group(2) @binding(4) var<uniform> style: StyleUniforms;

`;
function decls(renderClass, alphaMode) {
  return (alphaMode === "hashed" ? HASHED_ALPHA_DECLS : "") + (renderClass === "hair" ? HAIR_OVER_EYES_DECL : "");
}
function prelude(renderClass, alphaMode) {
  const discard = alphaMode === "hashed" ? "  if (alpha < hashed_alpha_threshold(input.restPos)) { discard; }" : "  if (alpha < 0.001) { discard; }";
  const gate = renderClass === "eye" ? EYE_REAR_GATE : "";
  const flip = renderClass === "eye" ? "" : "\n  n = select(-n, n, dot(n, v) >= 0.0);";
  return `@fragment fn fs(input: VertexOutput) -> FSOut {
  let tex_s = textureSample(diffuseTexture, diffuseSampler, input.uv);
  // MMD alpha semantics: material alpha \xD7 texture alpha.
  let alpha = material.alpha * tex_s.a;
${discard}

  var n = safe_normal(input.normal);
  let v = normalize(camera.viewPos - input.worldPos);${flip}
${gate}
  let l = -light.lights[0].direction.xyz;
  let sun = light.lights[0].color.xyz * light.lights[0].color.w;
  let amb = light.ambientColor.xyz;
  let shadow = sampleShadow(input.worldPos, n);
  let tex_color = tex_s.rgb;

`;
}
function epilogue(renderClass, alphaMode) {
  const alphaBase = alphaMode === "hashed" ? "1.0" : "alpha";
  if (renderClass === "hair") {
    return `  var outAlpha = ${alphaBase};
  if (IS_OVER_EYES) { outAlpha = ${alphaBase} * 0.25; }

  var out: FSOut;
  out.color = vec4f(final_color, outAlpha);
  out.mask = vec4f(1.0, 1.0, 0.0, out.color.a);
  return out;
`;
  }
  return `  var out: FSOut;
  out.color = vec4f(final_color, ${alphaBase});
  out.mask = vec4f(1.0, 1.0, 0.0, out.color.a);
  return out;
`;
}
function assembleModule(renderClass, alphaMode, fsBody, includeStyleUniforms) {
  return NODES_WGSL + COMMON_MATERIAL_PRELUDE_WGSL + (includeStyleUniforms ? STYLE_UNIFORMS_WGSL : "") + decls(renderClass, alphaMode) + prelude(renderClass, alphaMode) + fsBody + "\n" + epilogue(renderClass, alphaMode) + "}\n";
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/compile.js
var ID_RE = /^[a-z0-9_]+$/;
var err = (message, nodeId) => ({ severity: "error", nodeId, message });
var warn = (message, nodeId) => ({ severity: "warning", nodeId, message });
var COMPONENTS = ["x", "y", "z", "w"];
function assignStyleSlots(params2) {
  const slots = [];
  let vec4Index = 0;
  let comp = 0;
  for (const p of params2) {
    if (p.kind === "color") {
      if (comp > 0) {
        vec4Index++;
        comp = 0;
      }
      slots.push({ id: p.id, kind: "color", vec4Index, expr: `style.p[${vec4Index}].rgb` });
      vec4Index++;
    } else {
      const c = COMPONENTS[comp];
      slots.push({ id: p.id, kind: "float", vec4Index, component: c, expr: `style.p[${vec4Index}].${c}` });
      comp++;
      if (comp === 4) {
        vec4Index++;
        comp = 0;
      }
    }
  }
  return slots;
}
function validateGraph(graph, opts = {}) {
  const d = [];
  const nodes = /* @__PURE__ */ new Map();
  if (graph.version !== 1)
    d.push(err(`unsupported graph version: ${graph.version}`));
  if (graph.nodes.length > MAX_NODES)
    d.push(err(`graph has ${graph.nodes.length} nodes (max ${MAX_NODES})`));
  for (const node of graph.nodes) {
    if (!ID_RE.test(node.id))
      d.push(err(`invalid node id "${node.id}" (want /^[a-z0-9_]+$/)`, node.id));
    if (nodes.has(node.id))
      d.push(err(`duplicate node id "${node.id}"`, node.id));
    nodes.set(node.id, node);
    const spec = NODE_REGISTRY[node.type];
    if (!spec) {
      d.push(err(`unknown node type "${node.type}"`, node.id));
      continue;
    }
    for (const [socket, value] of Object.entries(node.inputs ?? {})) {
      const input = spec.inputs[socket];
      if (!input)
        d.push(err(`node "${node.id}" (${node.type}) has no input socket "${socket}"`, node.id));
      else if (!literalFits(value, input.type))
        d.push(err(`literal for "${node.id}.${socket}" doesn't fit ${input.type} socket`, node.id));
    }
  }
  const linkedInputs = /* @__PURE__ */ new Set();
  for (const link of graph.links) {
    const fromNode = nodes.get(link.from.node);
    const toNode = nodes.get(link.to.node);
    if (!fromNode) {
      d.push(err(`link source node "${link.from.node}" doesn't exist`));
      continue;
    }
    if (!toNode) {
      d.push(err(`link target node "${link.to.node}" doesn't exist`));
      continue;
    }
    const fromSpec = NODE_REGISTRY[fromNode.type];
    const toSpec = NODE_REGISTRY[toNode.type];
    if (!fromSpec || !toSpec)
      continue;
    const fromT = fromSpec.outputs[link.from.socket];
    if (!fromT) {
      d.push(err(`node "${link.from.node}" (${fromNode.type}) has no output socket "${link.from.socket}"`, link.from.node));
      continue;
    }
    const toInput = toSpec.inputs[link.to.socket];
    if (!toInput) {
      d.push(err(`node "${link.to.node}" (${toNode.type}) has no input socket "${link.to.socket}"`, link.to.node));
      continue;
    }
    if (toInput.type === "vec4") {
      d.push(err(`ramp stop colors must be literals \u2014 cannot link into "${link.to.node}.${link.to.socket}"`, link.to.node));
      continue;
    }
    if (!canConvert(fromT, toInput.type))
      d.push(err(`type mismatch: "${link.from.node}.${link.from.socket}" (${fromT}) \u2192 "${link.to.node}.${link.to.socket}" (${toInput.type})`, link.to.node));
    const key = `${link.to.node}.${link.to.socket}`;
    if (linkedInputs.has(key))
      d.push(err(`input "${key}" has more than one incoming link`, link.to.node));
    linkedInputs.add(key);
  }
  const params2 = graph.params ?? [];
  if (params2.length > MAX_PARAMS)
    d.push(err(`graph exposes ${params2.length} params (max ${MAX_PARAMS})`));
  const paramIds = /* @__PURE__ */ new Set();
  const paramTargets = /* @__PURE__ */ new Set();
  for (const p of params2) {
    if (paramIds.has(p.id))
      d.push(err(`duplicate param id "${p.id}"`));
    paramIds.add(p.id);
    const node = nodes.get(p.target.node);
    if (!node) {
      d.push(err(`param "${p.id}" targets missing node "${p.target.node}"`));
      continue;
    }
    const spec = NODE_REGISTRY[node.type];
    const input = spec?.inputs[p.target.socket];
    if (!input) {
      d.push(err(`param "${p.id}" targets missing socket "${p.target.node}.${p.target.socket}"`, p.target.node));
      continue;
    }
    const key = `${p.target.node}.${p.target.socket}`;
    if (linkedInputs.has(key))
      d.push(err(`param "${p.id}" targets linked socket "${key}" \u2014 sliders only override literals`, p.target.node));
    if (paramTargets.has(key))
      d.push(err(`params target socket "${key}" more than once`, p.target.node));
    paramTargets.add(key);
    const wantKind = p.kind === "color" ? "color" : "float";
    if (input.type !== wantKind)
      d.push(err(`param "${p.id}" is ${p.kind} but socket "${key}" is ${input.type}`, p.target.node));
    if (!literalFits(p.default, input.type))
      d.push(err(`param "${p.id}" default doesn't fit ${input.type}`, p.target.node));
  }
  const out = opts.previewNode ?? graph.output;
  const outNode = nodes.get(out.node);
  const outSpec = outNode ? NODE_REGISTRY[outNode.type] : void 0;
  const outT = outSpec?.outputs[out.socket];
  if (!outT)
    d.push(err(`output "${out.node}.${out.socket}" doesn't resolve`, out.node));
  else if (outT === "vec4")
    d.push(err(`output "${out.node}.${out.socket}" must be color or float`, out.node));
  return d;
}
function compileGraph(graph, opts = {}) {
  const fail = (diagnostics2) => ({
    ok: false,
    wgsl: "",
    fsBody: "",
    slotMap: assignStyleSlots(graph.params ?? []),
    diagnostics: diagnostics2,
    prunedNodes: []
  });
  const diagnostics = validateGraph(graph, opts);
  if (diagnostics.some((x) => x.severity === "error"))
    return fail(diagnostics);
  const nodes = new Map(graph.nodes.map((node) => [node.id, node]));
  const spec = (node) => NODE_REGISTRY[node.type];
  const incoming = /* @__PURE__ */ new Map();
  const dependsOn = /* @__PURE__ */ new Map();
  for (const id of nodes.keys())
    dependsOn.set(id, /* @__PURE__ */ new Set());
  for (const link of graph.links) {
    incoming.set(`${link.to.node}.${link.to.socket}`, link.from);
    dependsOn.get(link.to.node).add(link.from.node);
  }
  const out = opts.previewNode ?? graph.output;
  const reachable = /* @__PURE__ */ new Set();
  const stack = [out.node];
  while (stack.length) {
    const id = stack.pop();
    if (reachable.has(id))
      continue;
    reachable.add(id);
    for (const dep of dependsOn.get(id))
      stack.push(dep);
  }
  const prunedNodes = [...nodes.keys()].filter((id) => !reachable.has(id)).sort();
  for (const id of reachable) {
    const node = nodes.get(id);
    for (const [socket, input] of Object.entries(spec(node).inputs)) {
      if (input.requiresLink && !incoming.has(`${id}.${socket}`) && node.inputs?.[socket] === void 0)
        diagnostics.push(err(`input "${id}.${socket}" must be linked`, id));
    }
  }
  const params2 = graph.params ?? [];
  const slotMap = assignStyleSlots(params2);
  const paramBySocket = /* @__PURE__ */ new Map();
  params2.forEach((param, i) => {
    if (!reachable.has(param.target.node))
      diagnostics.push(warn(`param "${param.id}" targets pruned node "${param.target.node}" \u2014 slider has no effect`));
    paramBySocket.set(`${param.target.node}.${param.target.socket}`, { param, slot: slotMap[i] });
  });
  if (diagnostics.some((x) => x.severity === "error"))
    return fail(diagnostics);
  const remaining = /* @__PURE__ */ new Map();
  for (const id of reachable) {
    const deps = new Set([...dependsOn.get(id)].filter((dep) => reachable.has(dep)));
    remaining.set(id, deps);
  }
  const order = [];
  const ready = [...remaining.entries()].filter(([, deps]) => deps.size === 0).map(([id]) => id).sort();
  while (ready.length) {
    const id = ready.shift();
    order.push(id);
    for (const [other, deps] of remaining) {
      if (deps.delete(id) && deps.size === 0) {
        ready.push(other);
        ready.sort();
      }
    }
    remaining.delete(id);
  }
  if (remaining.size) {
    diagnostics.push(err(`cycle through nodes: ${[...remaining.keys()].sort().join(" \u2192 ")}`));
    return fail(diagnostics);
  }
  const varName = (id) => `n_${id}`;
  const usesStyle = { current: false };
  const outputExpr = (from, wantT) => {
    const fromNode = nodes.get(from.node);
    const fromSpec = spec(fromNode);
    const fromT = fromSpec.outputs[from.socket];
    const base = fromSpec.contextOutputs ? fromSpec.contextOutputs[from.socket] : varName(from.node) + (fromSpec.outputSelect?.[from.socket] ?? "");
    return convert(fromT, wantT, base);
  };
  const resolveInput = (node, socket, wantT) => {
    const key = `${node.id}.${socket}`;
    const link = incoming.get(key);
    if (link)
      return { expr: outputExpr(link, wantT) };
    const exposed = paramBySocket.get(key);
    if (exposed && !opts.inlineParams) {
      usesStyle.current = true;
      const raw = exposed.slot.expr;
      return { expr: exposed.param.kind === "float" ? convert("float", wantT, raw) : convert("color", wantT, raw) };
    }
    const inputSpec = spec(node).inputs[socket];
    const value = exposed?.param.default ?? node.inputs?.[socket] ?? inputSpec.default;
    if (value === void 0) {
      if (inputSpec.contextDefault)
        return { expr: inputSpec.contextDefault };
      throw new Error(`unresolved input ${key}`);
    }
    return { expr: fmtValue(value, wantT), literal: value };
  };
  const emitExpr = (node, args) => {
    const raw = {};
    for (const [k, v] of Object.entries(args))
      raw[k] = v.expr;
    if (node.type === "hue_sat" && args.hue.literal === 0.5)
      return `hue_sat_id(${raw.saturation}, ${raw.value}, ${raw.fac}, ${raw.color})`;
    if (node.type.startsWith("mix/") && node.type !== "mix/add_emit") {
      if (args.fac.literal === 0)
        return raw.a;
      if (node.type === "mix/blend" && args.fac.literal === 1)
        return raw.b;
    }
    if (node.type === "tex_noise" && args.detail.literal === 2 && args.roughness.literal === 0.5 && args.distortion.literal === 0)
      return `tex_noise_d2(${raw.vector}, ${raw.scale})`;
    return spec(node).emit(raw);
  };
  const lines = [];
  for (const id of order) {
    const node = nodes.get(id);
    const s = spec(node);
    if (s.contextOutputs)
      continue;
    const args = {};
    for (const [socket, input] of Object.entries(s.inputs))
      args[socket] = resolveInput(node, socket, input.type);
    lines.push(`  let ${varName(id)} = ${emitExpr(node, args)}; // @node:${id}`);
  }
  lines.push(`  let final_color = ${outputExpr(out, "color")}; // @node:${out.node}`);
  const fsBody = lines.join("\n");
  const wgsl = assembleModule(opts.renderClass ?? "auto", opts.alphaMode ?? "opaque", fsBody, usesStyle.current);
  return { ok: true, wgsl, fsBody, slotMap, diagnostics, prunedNodes };
}

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/default.js
var DEFAULT_GRAPH = {
  version: 1,
  name: "Principled BSDF",
  tags: ["default"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "mat", type: "material_diffuse" },
    { id: "base", type: "mix/multiply", inputs: { fac: 1 } },
    // texture × material diffuse
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 0.5, roughness: 0.5, spec_clamp: 10, sheen: 0, sheen_tint: 0 }
    }
  ],
  links: [
    { from: { node: "tex", socket: "color" }, to: { node: "base", socket: "a" } },
    { from: { node: "mat", socket: "color" }, to: { node: "base", socket: "b" } },
    { from: { node: "base", socket: "color" }, to: { node: "principled", socket: "base" } }
  ],
  output: { node: "principled", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/face.js
var FACE_GRAPH = {
  version: 1,
  name: "Face",
  tags: ["face"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    // ── toon shading ──
    { id: "str", type: "shader_to_rgb_diffuse" },
    { id: "toon", type: "ramp_constant_aa", inputs: { edge: 0.2966 } },
    { id: "shadow_tint", type: "hue_sat", inputs: { hue: 0.46000000834465027, saturation: 2, value: 0.3499999940395355, fac: 1 } },
    { id: "lit_tint", type: "hue_sat", inputs: { hue: 0.46000000834465027, saturation: 1.600000023841858, value: 1.5, fac: 1 } },
    { id: "toon_color", type: "mix/blend" },
    { id: "bc", type: "bright_contrast", inputs: { bright: 0.1, contrast: 0.2 } },
    { id: "emission3", type: "emission", inputs: { strength: 2.5 } },
    // ── warm rim (toon*0.5+0.5 → cardinal ramp) ──
    { id: "warm_mul", type: "math/multiply", inputs: { b: 0.5 } },
    { id: "warm_add", type: "math/add", inputs: { b: 0.5 } },
    { id: "warm_clamp", type: "math/clamp01" },
    {
      id: "warm_ramp",
      type: "ramp_cardinal",
      inputs: {
        pos0: 0.2409,
        color0: [0.2426, 0.068, 0.0588, 1],
        pos1: 0.4663,
        color1: [0.6677, 0.5024, 0.5126, 1]
      }
    },
    { id: "warm_emit", type: "emission", inputs: { strength: 0.30000001192092896 } },
    // ── rim1: fresnel × facing ──
    { id: "rim1_fres", type: "fresnel", inputs: { ior: 2 } },
    { id: "rim1_lw", type: "layer_weight/facing", inputs: { blend: 0.24 } },
    { id: "rim1_str", type: "math/multiply" },
    { id: "rim1", type: "emission", inputs: { color: [0.984157919883728, 0.6110184788703918, 0.5736401677131653] } },
    // ── rim2: fresnel × fresnel-layer-weight, powered (hair-style) ──
    { id: "rim2_fres", type: "fresnel", inputs: { ior: 1.45 } },
    { id: "rim2_lw", type: "layer_weight/fresnel", inputs: { blend: 0.61 } },
    { id: "rim2_raw", type: "math/multiply" },
    { id: "rim2_pow", type: "math/power", inputs: { b: 0.6300000548362732 } },
    { id: "rim2_mix", type: "mix_shader", inputs: { b: [1, 0.4684903025627136, 0.3698573112487793] } },
    // ── near-white texture gate emission ──
    { id: "gate", type: "math/greater_than", inputs: { b: 0.9300000071525574 } },
    { id: "gate_scale", type: "math/multiply", inputs: { b: 3 } },
    // ── npr stack (rim1 + rim2 + bright_emit + warm) ──
    { id: "npr_add1", type: "add_shader" },
    { id: "npr_add2", type: "add_shader" },
    { id: "npr_stack", type: "add_shader" },
    // ── principled with noise bump ──
    { id: "map", type: "mapping", inputs: { scl: [1, 1, 1.5] } },
    { id: "noise", type: "tex_noise", inputs: { scale: 1 } },
    { id: "noise_ramp", type: "ramp_linear", inputs: { pos0: 0, pos1: 1 } },
    { id: "bump", type: "bump", inputs: { strength: 0.324644535779953 } },
    { id: "principled_base", type: "mix/blend", inputs: { b: [0.6832, 0.1947, 0.1373] } },
    { id: "p_emit", type: "emission", inputs: { strength: 0.2 } },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 0.5, roughness: 0.3, spec_clamp: 10, sheen: 0, sheen_tint: 0 }
    },
    { id: "p_sum", type: "add_shader" },
    { id: "mix_shader_001", type: "mix_shader", inputs: { fac: 0.5 } }
  ],
  links: [
    // toon
    { from: { node: "str", socket: "value" }, to: { node: "toon", socket: "fac" } },
    { from: { node: "tex", socket: "color" }, to: { node: "shadow_tint", socket: "color" } },
    { from: { node: "tex", socket: "color" }, to: { node: "lit_tint", socket: "color" } },
    { from: { node: "toon", socket: "fac_out" }, to: { node: "toon_color", socket: "fac" } },
    { from: { node: "shadow_tint", socket: "color" }, to: { node: "toon_color", socket: "a" } },
    { from: { node: "lit_tint", socket: "color" }, to: { node: "toon_color", socket: "b" } },
    { from: { node: "toon_color", socket: "color" }, to: { node: "bc", socket: "color" } },
    { from: { node: "bc", socket: "color" }, to: { node: "emission3", socket: "color" } },
    // warm rim
    { from: { node: "toon", socket: "fac_out" }, to: { node: "warm_mul", socket: "a" } },
    { from: { node: "warm_mul", socket: "value" }, to: { node: "warm_add", socket: "a" } },
    { from: { node: "warm_add", socket: "value" }, to: { node: "warm_clamp", socket: "a" } },
    { from: { node: "warm_clamp", socket: "value" }, to: { node: "warm_ramp", socket: "fac" } },
    { from: { node: "warm_ramp", socket: "color" }, to: { node: "warm_emit", socket: "color" } },
    // rim1
    { from: { node: "rim1_fres", socket: "value" }, to: { node: "rim1_str", socket: "a" } },
    { from: { node: "rim1_lw", socket: "value" }, to: { node: "rim1_str", socket: "b" } },
    { from: { node: "rim1_str", socket: "value" }, to: { node: "rim1", socket: "strength" } },
    // rim2
    { from: { node: "rim2_fres", socket: "value" }, to: { node: "rim2_raw", socket: "a" } },
    { from: { node: "rim2_lw", socket: "value" }, to: { node: "rim2_raw", socket: "b" } },
    { from: { node: "rim2_raw", socket: "value" }, to: { node: "rim2_pow", socket: "a" } },
    { from: { node: "emission3", socket: "color" }, to: { node: "rim2_mix", socket: "a" } },
    { from: { node: "rim2_pow", socket: "value" }, to: { node: "rim2_mix", socket: "fac" } },
    // gate
    { from: { node: "tex", socket: "color" }, to: { node: "gate", socket: "a" } },
    { from: { node: "gate", socket: "value" }, to: { node: "gate_scale", socket: "a" } },
    // npr stack
    { from: { node: "rim1", socket: "color" }, to: { node: "npr_add1", socket: "a" } },
    { from: { node: "rim2_mix", socket: "color" }, to: { node: "npr_add1", socket: "b" } },
    { from: { node: "npr_add1", socket: "color" }, to: { node: "npr_add2", socket: "a" } },
    { from: { node: "gate_scale", socket: "value" }, to: { node: "npr_add2", socket: "b" } },
    { from: { node: "npr_add2", socket: "color" }, to: { node: "npr_stack", socket: "a" } },
    { from: { node: "warm_emit", socket: "color" }, to: { node: "npr_stack", socket: "b" } },
    // principled + noise bump
    { from: { node: "geo", socket: "rest_pos" }, to: { node: "map", socket: "vector" } },
    { from: { node: "map", socket: "vector" }, to: { node: "noise", socket: "vector" } },
    { from: { node: "noise", socket: "value" }, to: { node: "noise_ramp", socket: "fac" } },
    { from: { node: "noise_ramp", socket: "fac_out" }, to: { node: "bump", socket: "height" } },
    { from: { node: "geo", socket: "normal" }, to: { node: "bump", socket: "normal" } },
    { from: { node: "noise_ramp", socket: "fac_out" }, to: { node: "principled_base", socket: "fac" } },
    { from: { node: "bc", socket: "color" }, to: { node: "principled_base", socket: "a" } },
    { from: { node: "bc", socket: "color" }, to: { node: "p_emit", socket: "color" } },
    { from: { node: "principled_base", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "bump", socket: "vector" }, to: { node: "principled", socket: "normal" } },
    { from: { node: "principled", socket: "color" }, to: { node: "p_sum", socket: "a" } },
    { from: { node: "p_emit", socket: "color" }, to: { node: "p_sum", socket: "b" } },
    // final mix
    { from: { node: "npr_stack", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "p_sum", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/hair.js
var HAIR_GRAPH = {
  version: 1,
  name: "Hair",
  tags: ["hair"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    { id: "hs_shadow", type: "hue_sat", inputs: { hue: 0.5, saturation: 1.2, value: 0.5, fac: 1 } },
    { id: "hs_002", type: "hue_sat", inputs: { hue: 0.48, saturation: 1.2, value: 0.7, fac: 1 } },
    { id: "hs_001", type: "hue_sat", inputs: { hue: 0.5, saturation: 1.5, value: 1, fac: 1 } },
    { id: "str", type: "shader_to_rgb_diffuse" },
    { id: "ramp_008", type: "ramp_constant", inputs: { pos0: 0, color0: [0, 0, 0, 1], pos1: 0.2966, color1: [1, 1, 1, 1] } },
    { id: "mix_004", type: "mix/blend" },
    { id: "bc", type: "bright_contrast", inputs: { bright: 0.1, contrast: 0.2 } },
    { id: "sep_n", type: "separate_xyz" },
    { id: "bevel_clamp", type: "math/clamp01" },
    { id: "mix_003", type: "mix/blend" },
    { id: "fres", type: "fresnel", inputs: { ior: 1.45 } },
    { id: "lw", type: "layer_weight/fresnel", inputs: { blend: 0.61 } },
    { id: "rim_mul", type: "math/multiply" },
    { id: "rim_pow", type: "math/power", inputs: { b: 0.6300000548362732 } },
    {
      id: "mix_shader_002",
      type: "mix_shader",
      inputs: { b: [0.1673291176557541, 0.1673291176557541, 0.1673291176557541] }
    },
    { id: "gate", type: "math/greater_than", inputs: { b: 0.15000000596046448 } },
    { id: "gate_scale", type: "math/multiply", inputs: { b: 0.1 } },
    { id: "npr_add", type: "mix/add_emit" },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 1, roughness: 0.3, spec_clamp: 10, sheen: 0, sheen_tint: 0 }
    },
    { id: "mix_shader_001", type: "mix_shader", inputs: { fac: 0.2 } }
  ],
  links: [
    { from: { node: "tex", socket: "color" }, to: { node: "hs_shadow", socket: "color" } },
    { from: { node: "hs_shadow", socket: "color" }, to: { node: "hs_002", socket: "color" } },
    { from: { node: "tex", socket: "color" }, to: { node: "hs_001", socket: "color" } },
    { from: { node: "str", socket: "value" }, to: { node: "ramp_008", socket: "fac" } },
    { from: { node: "ramp_008", socket: "fac_out" }, to: { node: "mix_004", socket: "fac" } },
    { from: { node: "hs_002", socket: "color" }, to: { node: "mix_004", socket: "a" } },
    { from: { node: "hs_001", socket: "color" }, to: { node: "mix_004", socket: "b" } },
    { from: { node: "mix_004", socket: "color" }, to: { node: "bc", socket: "color" } },
    { from: { node: "geo", socket: "normal" }, to: { node: "sep_n", socket: "vector" } },
    { from: { node: "sep_n", socket: "y" }, to: { node: "bevel_clamp", socket: "a" } },
    { from: { node: "bevel_clamp", socket: "value" }, to: { node: "mix_003", socket: "fac" } },
    { from: { node: "bc", socket: "color" }, to: { node: "mix_003", socket: "a" } },
    { from: { node: "hs_002", socket: "color" }, to: { node: "mix_003", socket: "b" } },
    { from: { node: "fres", socket: "value" }, to: { node: "rim_mul", socket: "a" } },
    { from: { node: "lw", socket: "value" }, to: { node: "rim_mul", socket: "b" } },
    { from: { node: "rim_mul", socket: "value" }, to: { node: "rim_pow", socket: "a" } },
    { from: { node: "mix_003", socket: "color" }, to: { node: "mix_shader_002", socket: "a" } },
    { from: { node: "rim_pow", socket: "value" }, to: { node: "mix_shader_002", socket: "fac" } },
    { from: { node: "tex", socket: "color" }, to: { node: "gate", socket: "a" } },
    { from: { node: "gate", socket: "value" }, to: { node: "gate_scale", socket: "a" } },
    { from: { node: "mix_shader_002", socket: "color" }, to: { node: "npr_add", socket: "a" } },
    { from: { node: "gate_scale", socket: "value" }, to: { node: "npr_add", socket: "b" } },
    { from: { node: "bc", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "npr_add", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "principled", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
  // Adjust-tier params deliberately absent: which sockets deserve sliders (and what
  // they're called) is preset-author curation done in reze.design, not engine data.
  // The exposed-param mechanism itself is covered by tests/graph.test.mjs.
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/body.js
var BODY_GRAPH = {
  version: 1,
  name: "Body",
  tags: ["body"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    { id: "str", type: "shader_to_rgb_diffuse" },
    { id: "toon", type: "ramp_constant", inputs: { pos0: 0, pos1: 0.2966 } },
    { id: "shadow_tint", type: "hue_sat", inputs: { hue: 0.5, saturation: 2, value: 0.3499999940395355, fac: 1 } },
    { id: "lit_tint", type: "hue_sat", inputs: { hue: 0.5, saturation: 1.5, value: 1, fac: 1 } },
    { id: "toon_color", type: "mix/blend" },
    { id: "bc", type: "bright_contrast", inputs: { bright: 0.1, contrast: 0.2 } },
    { id: "emission3", type: "emission", inputs: { strength: 4 } },
    { id: "warm_add", type: "math/add", inputs: { b: 0.5 } },
    { id: "warm_clamp", type: "math/clamp01" },
    {
      id: "warm_ramp",
      type: "ramp_cardinal",
      inputs: {
        pos0: 0.2409,
        color0: [0.2426, 0.068, 0.0588, 1],
        pos1: 0.4663,
        color1: [0.6677, 0.5024, 0.5126, 1]
      }
    },
    { id: "warm_emit", type: "emission", inputs: { strength: 0.30000001192092896 } },
    { id: "rim1_fres", type: "fresnel", inputs: { ior: 2 } },
    { id: "rim1_lw", type: "layer_weight/facing", inputs: { blend: 0.24000005424022675 } },
    { id: "rim1_str", type: "math/multiply" },
    { id: "rim1", type: "emission", inputs: { color: [0.984157919883728, 0.6110184788703918, 0.5736401677131653] } },
    { id: "rim2_lw", type: "layer_weight/facing", inputs: { blend: 0.20000000298023224 } },
    { id: "rim2_pow", type: "math/power", inputs: { b: 1.4300000667572021 } },
    { id: "rim2_ramp", type: "ramp_cardinal", inputs: { pos0: 0, pos1: 0.5052 } },
    { id: "rim2_mix", type: "mix_shader", inputs: { b: [1, 0.4303792119026184, 0.3315804898738861] } },
    { id: "npr_add1", type: "add_shader" },
    { id: "npr_stack", type: "add_shader" },
    { id: "map", type: "mapping", inputs: { scl: [1, 1, 1.5] } },
    { id: "noise", type: "tex_noise", inputs: { scale: 1 } },
    { id: "noise_ramp", type: "ramp_linear", inputs: { pos0: 0, pos1: 1 } },
    { id: "bump", type: "bump", inputs: { strength: 0.324644535779953 } },
    {
      id: "principled_base",
      type: "mix/blend",
      inputs: { b: [0.6831911206245422, 0.19474034011363983, 0.13732507824897766] }
    },
    { id: "p_emit", type: "emission", inputs: { strength: 0.2 } },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 0.5, roughness: 0.3, spec_clamp: 10, sheen: 0, sheen_tint: 0 }
    },
    { id: "p_sum", type: "add_shader" },
    { id: "mix_shader_001", type: "mix_shader", inputs: { fac: 0.5 } }
  ],
  links: [
    { from: { node: "str", socket: "value" }, to: { node: "toon", socket: "fac" } },
    { from: { node: "tex", socket: "color" }, to: { node: "shadow_tint", socket: "color" } },
    { from: { node: "tex", socket: "color" }, to: { node: "lit_tint", socket: "color" } },
    { from: { node: "toon", socket: "fac_out" }, to: { node: "toon_color", socket: "fac" } },
    { from: { node: "shadow_tint", socket: "color" }, to: { node: "toon_color", socket: "a" } },
    { from: { node: "lit_tint", socket: "color" }, to: { node: "toon_color", socket: "b" } },
    { from: { node: "toon_color", socket: "color" }, to: { node: "bc", socket: "color" } },
    { from: { node: "bc", socket: "color" }, to: { node: "emission3", socket: "color" } },
    { from: { node: "toon", socket: "fac_out" }, to: { node: "warm_add", socket: "a" } },
    { from: { node: "warm_add", socket: "value" }, to: { node: "warm_clamp", socket: "a" } },
    { from: { node: "warm_clamp", socket: "value" }, to: { node: "warm_ramp", socket: "fac" } },
    { from: { node: "warm_ramp", socket: "color" }, to: { node: "warm_emit", socket: "color" } },
    { from: { node: "rim1_fres", socket: "value" }, to: { node: "rim1_str", socket: "a" } },
    { from: { node: "rim1_lw", socket: "value" }, to: { node: "rim1_str", socket: "b" } },
    { from: { node: "rim1_str", socket: "value" }, to: { node: "rim1", socket: "strength" } },
    { from: { node: "rim2_lw", socket: "value" }, to: { node: "rim2_pow", socket: "a" } },
    { from: { node: "rim2_pow", socket: "value" }, to: { node: "rim2_ramp", socket: "fac" } },
    { from: { node: "emission3", socket: "color" }, to: { node: "rim2_mix", socket: "a" } },
    { from: { node: "rim2_ramp", socket: "fac_out" }, to: { node: "rim2_mix", socket: "fac" } },
    { from: { node: "rim1", socket: "color" }, to: { node: "npr_add1", socket: "a" } },
    { from: { node: "rim2_mix", socket: "color" }, to: { node: "npr_add1", socket: "b" } },
    { from: { node: "npr_add1", socket: "color" }, to: { node: "npr_stack", socket: "a" } },
    { from: { node: "warm_emit", socket: "color" }, to: { node: "npr_stack", socket: "b" } },
    { from: { node: "geo", socket: "rest_pos" }, to: { node: "map", socket: "vector" } },
    { from: { node: "map", socket: "vector" }, to: { node: "noise", socket: "vector" } },
    { from: { node: "noise", socket: "value" }, to: { node: "noise_ramp", socket: "fac" } },
    { from: { node: "noise_ramp", socket: "fac_out" }, to: { node: "bump", socket: "height" } },
    { from: { node: "geo", socket: "normal" }, to: { node: "bump", socket: "normal" } },
    { from: { node: "noise_ramp", socket: "fac_out" }, to: { node: "principled_base", socket: "fac" } },
    { from: { node: "bc", socket: "color" }, to: { node: "principled_base", socket: "a" } },
    { from: { node: "bc", socket: "color" }, to: { node: "p_emit", socket: "color" } },
    { from: { node: "principled_base", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "bump", socket: "vector" }, to: { node: "principled", socket: "normal" } },
    { from: { node: "principled", socket: "color" }, to: { node: "p_sum", socket: "a" } },
    { from: { node: "p_emit", socket: "color" }, to: { node: "p_sum", socket: "b" } },
    { from: { node: "npr_stack", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "p_sum", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/eye.js
var EYE_GRAPH = {
  version: 1,
  name: "Eye",
  tags: ["eye"],
  nodes: [
    { id: "tex", type: "texture" },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 0.5, roughness: 0.5, spec_clamp: 1e30, sheen: 0, sheen_tint: 0 }
    },
    { id: "emission", type: "emission", inputs: { strength: 1.5 } },
    { id: "add", type: "add_shader" }
  ],
  links: [
    { from: { node: "tex", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "tex", socket: "color" }, to: { node: "emission", socket: "color" } },
    { from: { node: "principled", socket: "color" }, to: { node: "add", socket: "a" } },
    { from: { node: "emission", socket: "color" }, to: { node: "add", socket: "b" } }
  ],
  output: { node: "add", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/stockings.js
var STOCKINGS_GRAPH = {
  version: 1,
  name: "Stockings",
  tags: ["stockings"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    { id: "map", type: "mapping", inputs: { loc: [1, 1, 1], rot: [0, 1.5708, 1.5708] } },
    { id: "grad", type: "tex_gradient" },
    { id: "ramp_001", type: "ramp_tri" },
    { id: "ramp_002", type: "ramp_cardinal", inputs: { pos0: 0, pos1: 0.9565 } },
    { id: "facing", type: "layer_weight/facing", inputs: { blend: 0.4 } },
    { id: "ramp_face", type: "ramp_cardinal", inputs: { pos0: 0, pos1: 0.5435 } },
    { id: "mix_001", type: "mix/blend", inputs: { fac: 0.5, a: [1, 1, 1] } },
    { id: "mask", type: "mix/lighten", inputs: { fac: 0.5 } },
    { id: "emission_hs", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 5, fac: 1 } },
    {
      id: "principled",
      type: "principled",
      inputs: {
        metallic: 0.1,
        specular: 1,
        roughness: 0.5,
        spec_clamp: 1e30,
        sheen: 0.7017999887466431,
        sheen_tint: 0.5
      }
    },
    { id: "mix_shader_001", type: "mix_shader" }
  ],
  links: [
    { from: { node: "geo", socket: "uv" }, to: { node: "map", socket: "vector" } },
    { from: { node: "map", socket: "vector" }, to: { node: "grad", socket: "vector" } },
    { from: { node: "grad", socket: "value" }, to: { node: "ramp_001", socket: "fac" } },
    { from: { node: "ramp_001", socket: "value" }, to: { node: "ramp_002", socket: "fac" } },
    { from: { node: "facing", socket: "value" }, to: { node: "ramp_face", socket: "fac" } },
    { from: { node: "ramp_face", socket: "fac_out" }, to: { node: "mix_001", socket: "b" } },
    { from: { node: "mix_001", socket: "color" }, to: { node: "mask", socket: "a" } },
    { from: { node: "ramp_002", socket: "fac_out" }, to: { node: "mask", socket: "b" } },
    { from: { node: "tex", socket: "color" }, to: { node: "emission_hs", socket: "color" } },
    { from: { node: "tex", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "emission_hs", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "principled", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } },
    { from: { node: "mask", socket: "color" }, to: { node: "mix_shader_001", socket: "fac" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/metal.js
var METAL_GRAPH = {
  version: 1,
  name: "Metal",
  tags: ["metal"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    { id: "tex_tint", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 0.800000011920929, fac: 1 } },
    { id: "str", type: "shader_to_rgb_diffuse" },
    { id: "ramp_008", type: "ramp_constant_aa", inputs: { edge: 0.2966 } },
    { id: "mix04_fac", type: "math/multiply", inputs: { b: 0.5 } },
    { id: "dark_tex", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 0.19999998807907104, fac: 1 } },
    { id: "mix_004", type: "mix/blend" },
    { id: "hue_004", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 2, fac: 1 } },
    { id: "npr_overlay", type: "mix/overlay", inputs: { fac: 1 } },
    { id: "npr_emit", type: "emission", inputs: { strength: 8.100000381469727 } },
    { id: "voro_cross", type: "vect_cross", inputs: { b: [0, 1, 0] } },
    { id: "voro", type: "tex_voronoi/color", inputs: { scale: 4.3 } },
    { id: "voro_ramp", type: "ramp_linear", inputs: { pos0: 0, pos1: 1 } },
    { id: "hue_006", type: "hue_sat", inputs: { hue: 0.5, saturation: 1.5, value: 1.2999999523162842, fac: 1 } },
    { id: "albedo", type: "mix/blend" },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 1, specular: 1, roughness: 0.3, spec_clamp: 1e30, sheen: 0, sheen_tint: 0 }
    },
    { id: "mix_shader_001", type: "mix_shader", inputs: { fac: 0.6967 } }
  ],
  links: [
    { from: { node: "tex", socket: "color" }, to: { node: "tex_tint", socket: "color" } },
    { from: { node: "str", socket: "value" }, to: { node: "ramp_008", socket: "fac" } },
    { from: { node: "ramp_008", socket: "fac_out" }, to: { node: "mix04_fac", socket: "a" } },
    { from: { node: "tex_tint", socket: "color" }, to: { node: "dark_tex", socket: "color" } },
    { from: { node: "mix04_fac", socket: "value" }, to: { node: "mix_004", socket: "fac" } },
    { from: { node: "dark_tex", socket: "color" }, to: { node: "mix_004", socket: "a" } },
    { from: { node: "tex_tint", socket: "color" }, to: { node: "mix_004", socket: "b" } },
    { from: { node: "mix_004", socket: "color" }, to: { node: "hue_004", socket: "color" } },
    { from: { node: "mix_004", socket: "color" }, to: { node: "npr_overlay", socket: "a" } },
    { from: { node: "hue_004", socket: "color" }, to: { node: "npr_overlay", socket: "b" } },
    { from: { node: "npr_overlay", socket: "color" }, to: { node: "npr_emit", socket: "color" } },
    { from: { node: "geo", socket: "reflection" }, to: { node: "voro_cross", socket: "a" } },
    { from: { node: "voro_cross", socket: "vector" }, to: { node: "voro", socket: "vector" } },
    { from: { node: "voro", socket: "color" }, to: { node: "voro_ramp", socket: "fac" } },
    { from: { node: "tex_tint", socket: "color" }, to: { node: "hue_006", socket: "color" } },
    { from: { node: "voro_ramp", socket: "fac_out" }, to: { node: "albedo", socket: "fac" } },
    { from: { node: "voro_ramp", socket: "fac_out" }, to: { node: "albedo", socket: "a" } },
    { from: { node: "hue_006", socket: "color" }, to: { node: "albedo", socket: "b" } },
    { from: { node: "albedo", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "npr_emit", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "principled", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/cloth_smooth.js
var CLOTH_SMOOTH_GRAPH = {
  version: 1,
  name: "Smooth Cloth",
  tags: ["cloth_smooth"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    { id: "str", type: "shader_to_rgb_diffuse" },
    { id: "ramp_008", type: "ramp_constant_aa", inputs: { edge: 0.2966 } },
    { id: "mix04_fac", type: "math/multiply", inputs: { b: 0.5 } },
    { id: "dark_tex", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 0.19999998807907104, fac: 1 } },
    { id: "mix_004", type: "mix/blend" },
    { id: "sep_n", type: "separate_xyz" },
    { id: "bevel_clamp", type: "math/clamp01" },
    { id: "mix_003", type: "mix/blend" },
    { id: "hue_004", type: "hue_sat", inputs: { hue: 0.5, saturation: 0.800000011920929, value: 2, fac: 1 } },
    { id: "npr_overlay", type: "mix/overlay", inputs: { fac: 1 } },
    { id: "npr_emit", type: "emission", inputs: { strength: 18.200000762939453 } },
    { id: "principled_base", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 0.800000011920929, fac: 1 } },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 0.8, roughness: 0.5, spec_clamp: 10, sheen: 0, sheen_tint: 0 }
    },
    { id: "mix_shader_001", type: "mix_shader", inputs: { fac: 0.8999999761581421 } }
  ],
  links: [
    { from: { node: "str", socket: "value" }, to: { node: "ramp_008", socket: "fac" } },
    { from: { node: "ramp_008", socket: "fac_out" }, to: { node: "mix04_fac", socket: "a" } },
    { from: { node: "tex", socket: "color" }, to: { node: "dark_tex", socket: "color" } },
    { from: { node: "mix04_fac", socket: "value" }, to: { node: "mix_004", socket: "fac" } },
    { from: { node: "dark_tex", socket: "color" }, to: { node: "mix_004", socket: "a" } },
    { from: { node: "tex", socket: "color" }, to: { node: "mix_004", socket: "b" } },
    { from: { node: "geo", socket: "normal" }, to: { node: "sep_n", socket: "vector" } },
    { from: { node: "sep_n", socket: "y" }, to: { node: "bevel_clamp", socket: "a" } },
    { from: { node: "bevel_clamp", socket: "value" }, to: { node: "mix_003", socket: "fac" } },
    { from: { node: "mix_004", socket: "color" }, to: { node: "mix_003", socket: "a" } },
    { from: { node: "dark_tex", socket: "color" }, to: { node: "mix_003", socket: "b" } },
    { from: { node: "mix_003", socket: "color" }, to: { node: "hue_004", socket: "color" } },
    { from: { node: "mix_003", socket: "color" }, to: { node: "npr_overlay", socket: "a" } },
    { from: { node: "hue_004", socket: "color" }, to: { node: "npr_overlay", socket: "b" } },
    { from: { node: "npr_overlay", socket: "color" }, to: { node: "npr_emit", socket: "color" } },
    { from: { node: "tex", socket: "color" }, to: { node: "principled_base", socket: "color" } },
    { from: { node: "principled_base", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "npr_emit", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "principled", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/graph/presets/cloth_rough.js
var CLOTH_ROUGH_GRAPH = {
  version: 1,
  name: "Rough Cloth",
  tags: ["cloth_rough"],
  nodes: [
    { id: "tex", type: "texture" },
    { id: "geo", type: "geometry" },
    { id: "str", type: "shader_to_rgb_diffuse" },
    { id: "ramp_008", type: "ramp_constant_aa", inputs: { edge: 0.2966 } },
    { id: "mix04_fac", type: "math/multiply", inputs: { b: 0.5 } },
    { id: "dark_tex", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 0.19999998807907104, fac: 1 } },
    { id: "mix_004", type: "mix/blend" },
    { id: "sep_n", type: "separate_xyz" },
    { id: "bevel_clamp", type: "math/clamp01" },
    { id: "mix_003", type: "mix/blend" },
    { id: "hue_004", type: "hue_sat", inputs: { hue: 0.5, saturation: 0.800000011920929, value: 2, fac: 1 } },
    { id: "npr_overlay", type: "mix/overlay", inputs: { fac: 1 } },
    { id: "npr_emit", type: "emission", inputs: { strength: 18.200000762939453 } },
    { id: "noise", type: "tex_noise", inputs: { scale: 17.7 } },
    { id: "noise_ramp", type: "ramp_linear", inputs: { pos0: 0, pos1: 1 } },
    { id: "bump", type: "bump", inputs: { strength: 1 } },
    { id: "principled_base", type: "hue_sat", inputs: { hue: 0.5, saturation: 1, value: 0.800000011920929, fac: 1 } },
    {
      id: "principled",
      type: "principled",
      inputs: { metallic: 0, specular: 0.8, roughness: 0.8187, spec_clamp: 10, sheen: 0, sheen_tint: 0 }
    },
    { id: "mix_shader_001", type: "mix_shader", inputs: { fac: 0.8999999761581421 } }
  ],
  links: [
    { from: { node: "str", socket: "value" }, to: { node: "ramp_008", socket: "fac" } },
    { from: { node: "ramp_008", socket: "fac_out" }, to: { node: "mix04_fac", socket: "a" } },
    { from: { node: "tex", socket: "color" }, to: { node: "dark_tex", socket: "color" } },
    { from: { node: "mix04_fac", socket: "value" }, to: { node: "mix_004", socket: "fac" } },
    { from: { node: "dark_tex", socket: "color" }, to: { node: "mix_004", socket: "a" } },
    { from: { node: "tex", socket: "color" }, to: { node: "mix_004", socket: "b" } },
    { from: { node: "geo", socket: "normal" }, to: { node: "sep_n", socket: "vector" } },
    { from: { node: "sep_n", socket: "y" }, to: { node: "bevel_clamp", socket: "a" } },
    { from: { node: "bevel_clamp", socket: "value" }, to: { node: "mix_003", socket: "fac" } },
    { from: { node: "mix_004", socket: "color" }, to: { node: "mix_003", socket: "a" } },
    { from: { node: "dark_tex", socket: "color" }, to: { node: "mix_003", socket: "b" } },
    { from: { node: "mix_003", socket: "color" }, to: { node: "hue_004", socket: "color" } },
    { from: { node: "mix_003", socket: "color" }, to: { node: "npr_overlay", socket: "a" } },
    { from: { node: "hue_004", socket: "color" }, to: { node: "npr_overlay", socket: "b" } },
    { from: { node: "npr_overlay", socket: "color" }, to: { node: "npr_emit", socket: "color" } },
    { from: { node: "geo", socket: "rest_pos" }, to: { node: "noise", socket: "vector" } },
    { from: { node: "noise", socket: "value" }, to: { node: "noise_ramp", socket: "fac" } },
    { from: { node: "noise_ramp", socket: "fac_out" }, to: { node: "bump", socket: "height" } },
    { from: { node: "geo", socket: "normal" }, to: { node: "bump", socket: "normal" } },
    { from: { node: "tex", socket: "color" }, to: { node: "principled_base", socket: "color" } },
    { from: { node: "principled_base", socket: "color" }, to: { node: "principled", socket: "base" } },
    { from: { node: "bump", socket: "vector" }, to: { node: "principled", socket: "normal" } },
    { from: { node: "npr_emit", socket: "color" }, to: { node: "mix_shader_001", socket: "a" } },
    { from: { node: "principled", socket: "color" }, to: { node: "mix_shader_001", socket: "b" } }
  ],
  output: { node: "mix_shader_001", socket: "color" }
};

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/engine.js
var PRESET_NAME_HINTS = [
  ["stockings", ["\u9774\u4E0B", "\u30BD\u30C3\u30AF\u30B9", "\u30BF\u30A4\u30C4", "\u30CB\u30FC\u30BD", "\u889C", "stocking", "socks", "tights"]],
  [
    "eye",
    ["\u767D\u76EE", "\u76EE\u5F71", "\u4E8C\u91CD", "\u776B", "\u307E\u3064\u3052", "\u307E\u3086", "\u7709", "\u76EE", "\u77B3", "\u773C", "eye", "iris", "pupil", "lash", "brow"]
  ],
  // face also catches mouth-interior parts (tongue / teeth / gums / oral cavity), which
  // share the face material family. Bare 口 is omitted — it collides with 袖口 (cuff).
  [
    "face",
    ["\u9854", "\u989C", "\u984F", "\u8138", "\u81C9", "\u304B\u304A", "face", "\u820C", "tongue", "\u7259", "\u7259\u9F7F", "\u9F7F", "\u6B6F", "teeth", "tooth", "\u53E3\u8154", "\u53E3\u5185", "mouth", "\u5634", "\u5507", "\u6B6F\u830E", "gums"]
  ],
  ["hair", ["\u524D\u9AEA", "\u5F8C\u9AEA", "\u9AEA", "\u9AEE", "\u5934\u53D1", "\u982D\u9AEA", "\u3082\u307F\u3042\u3052", "\u30A2\u30DB\u6BDB", "\u30D8\u30A2", "hair", "ahoge", "bang"]],
  ["body", ["\u808C", "\u76AE\u80A4", "skin"]],
  ["metal", ["\u91D1\u5C5E", "\u30E1\u30BF\u30EB", "metal", "earring", "\u8033\u73AF", "\u8033\u74B0"]],
  [
    "cloth_smooth",
    [
      "\u670D",
      "\u8863",
      "\u88D9",
      "\u88E4",
      "\u30B9\u30AB\u30FC\u30C8",
      "\u30EF\u30F3\u30D4",
      "\u30EA\u30DC\u30F3",
      "\u8896",
      "\u9774",
      "\u978B",
      "\u5E3D",
      "\u4F53",
      "\u98FE",
      "\u9970",
      "\u5C3E",
      "\u5957",
      // 外套 (coat), 手套 (gloves)
      "\u817F",
      // 腿环 (leg ring/garter) and other leg-wear accessories
      "\u5E26",
      // straps and bands: 头带/发带/背带/腰带
      "\u7EF3",
      // ropes: 背绳/腰绳
      "\u7EB1",
      // gauze/veils: 头纱
      "\u80A9\u5E03",
      // shoulder cloth/drape
      "\u80CC\u7403",
      // back ornament sphere
      "\u8170\u82B1",
      // waist flower
      "\u82B1\u854A",
      // flower pistil ornament
      "skirt",
      "dress",
      "ribbon",
      "sleeve",
      "shoes",
      "shirt",
      "short",
      // shorts
      "boot",
      "hat",
      "cloth",
      "accessor",
      "trigger"
    ]
  ]
];
function resolvePreset(materialName, map) {
  if (map) {
    for (const [preset, names] of Object.entries(map)) {
      if (names && names.includes(materialName))
        return preset;
    }
  }
  const lower = materialName.toLowerCase();
  for (const [preset, hints] of PRESET_NAME_HINTS) {
    for (const hint of hints) {
      if (lower.includes(hint))
        return preset;
    }
  }
  return null;
}
var PRESET_GROUP_INFO = {
  default: { graph: DEFAULT_GRAPH, renderClass: "auto", alphaMode: "opaque" },
  face: { graph: FACE_GRAPH, renderClass: "auto", alphaMode: "opaque" },
  hair: { graph: HAIR_GRAPH, renderClass: "hair", alphaMode: "opaque" },
  body: { graph: BODY_GRAPH, renderClass: "auto", alphaMode: "opaque" },
  eye: { graph: EYE_GRAPH, renderClass: "eye", alphaMode: "opaque" },
  stockings: { graph: STOCKINGS_GRAPH, renderClass: "auto", alphaMode: "hashed" },
  metal: { graph: METAL_GRAPH, renderClass: "auto", alphaMode: "opaque" },
  cloth_smooth: { graph: CLOTH_SMOOTH_GRAPH, renderClass: "auto", alphaMode: "opaque" },
  cloth_rough: { graph: CLOTH_ROUGH_GRAPH, renderClass: "auto", alphaMode: "opaque" }
};
function nodeIdForWgslLine(wgsl, lineNum) {
  const lines = wgsl.split("\n");
  for (let i = Math.min(lineNum - 1, lines.length - 1); i >= 0; i--) {
    const m = lines[i].match(/\/\/ @node:([a-z0-9_]+)/);
    if (m)
      return m[1];
  }
  return void 0;
}
var DEFAULT_BLOOM_OPTIONS = {
  enabled: true,
  threshold: 0.5,
  knee: 0.5,
  radius: 4,
  color: new Vec3(1, 0.7247558832168579, 0.6487361788749695),
  intensity: 0.05,
  clamp: 0
};
var DEFAULT_VIEW_TRANSFORM = {
  exposure: 0.6,
  gamma: 1,
  look: "medium_high_contrast"
};
var NEUTRAL_GRADE_CHANNEL = 0.5;
var DEFAULT_COLOR_GRADING = {
  shadows: new Vec3(NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL),
  midtones: new Vec3(NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL),
  highlights: new Vec3(NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL),
  contrast: 1,
  saturation: 1
};
var DEFAULT_ENGINE_OPTIONS = {
  world: { color: new Vec3(0.4014, 0.4944, 0.647), strength: 0.3 },
  sun: { color: new Vec3(1, 1, 1), strength: 2, direction: new Vec3(-0.0873, -0.3844, 0.919) },
  camera: { distance: 26.6, target: new Vec3(0, 12.5, 0), fov: Math.PI / 4 },
  onRaycast: void 0
};
function buildAlphaSampler(source, rgba, width, height) {
  try {
    const w = Math.max(1, Math.min(128, width));
    const h = Math.max(1, Math.min(128, height));
    const canvas2 = new OffscreenCanvas(w, h);
    const cx = canvas2.getContext("2d", { willReadFrequently: true });
    if (!cx)
      return null;
    if (source) {
      cx.drawImage(source, 0, 0, w, h);
    } else if (rgba) {
      const tmp = new OffscreenCanvas(width, height);
      const tcx = tmp.getContext("2d");
      if (!tcx)
        return null;
      tcx.putImageData(new ImageData(new Uint8ClampedArray(rgba), width, height), 0, 0);
      cx.drawImage(tmp, 0, 0, w, h);
    } else {
      return null;
    }
    const img = cx.getImageData(0, 0, w, h).data;
    const a = new Uint8ClampedArray(w * h);
    for (let i = 0; i < w * h; i++)
      a[i] = img[i * 4 + 3];
    return { a, w, h };
  } catch {
    return null;
  }
}
var SHEER_ALPHA_THRESHOLD = 0.7;
function materialAlphaStats(verts, indices, firstIndex, count, sampler) {
  if (!sampler)
    return { avg: 1, translucentFrac: 0 };
  const triCount = Math.floor(count / 3);
  if (triCount === 0)
    return { avg: 1, translucentFrac: 0 };
  const step = Math.max(1, Math.floor(triCount / 400));
  let sum = 0;
  let translucent = 0;
  let n = 0;
  for (let t = 0; t < triCount; t += step) {
    const i0 = indices[firstIndex + t * 3];
    const i1 = indices[firstIndex + t * 3 + 1];
    const i2 = indices[firstIndex + t * 3 + 2];
    const u = (verts[i0 * 8 + 6] + verts[i1 * 8 + 6] + verts[i2 * 8 + 6]) / 3;
    const v = (verts[i0 * 8 + 7] + verts[i1 * 8 + 7] + verts[i2 * 8 + 7]) / 3;
    const x = Math.min(sampler.w - 1, Math.max(0, Math.floor((u - Math.floor(u)) * sampler.w)));
    const y = Math.min(sampler.h - 1, Math.max(0, Math.floor((v - Math.floor(v)) * sampler.h)));
    const a = sampler.a[y * sampler.w + x];
    sum += a;
    if (a > 8 && a < 247)
      translucent++;
    n++;
  }
  if (n === 0)
    return { avg: 1, translucentFrac: 0 };
  return { avg: sum / n / 255, translucentFrac: translucent / n };
}
var Engine = class _Engine {
  static getInstance() {
    if (!_Engine.instance) {
      throw new Error("Engine not ready: create Engine, await init(), then load models via engine.loadModel().");
    }
    return _Engine.instance;
  }
  constructor(canvas2, options) {
    this.cameraMatrixData = new Float32Array(36);
    this.lightData = new Float32Array(64);
    this.lightCount = 0;
    this.resizeObserver = null;
    this.resizePending = false;
    this.selectedMaterial = null;
    this.selectedBone = null;
    this.gizmoColorBindGroups = [];
    this.gizmoDrag = null;
    this.hdrFormat = "rgba16float";
    this.compositeUniformData = new Float32Array(40);
    this.backgroundColor = null;
    this.backdropEquirectTexture = null;
    this.backdropEquirectView = null;
    this.backgroundEffect = null;
    this.bgEffectEpochMs = 0;
    this.compositeBloomView = null;
    this.bloomBlitUniformData = new Float32Array(4);
    this.bloomUpsampleUniformData = new Float32Array(4);
    this.bloomMipCount = 0;
    this.bloomDownMipViews = [];
    this.bloomUpMipViews = [];
    this.bloomDownsampleBindGroups = [];
    this.bloomUpsampleBindGroups = [];
    this.hasGround = false;
    this.shadowLightVPMatrix = new Float32Array(16);
    this.groundDrawCall = null;
    this.lastTouchTime = 0;
    this.DOUBLE_TAP_DELAY = 300;
    this.pendingPick = null;
    this.modelInstances = /* @__PURE__ */ new Map();
    this.textureCache = /* @__PURE__ */ new Map();
    this.textureAlphaCache = /* @__PURE__ */ new Map();
    this.mipBlitPipeline = null;
    this.mipBlitSampler = null;
    this._nextDefaultModelId = 0;
    this.ikEnabled = true;
    this.physicsEnabled = true;
    this.gravity = new Vec3(0, -98, 0);
    this.wind = null;
    this.useGpuMorphs = true;
    this.cameraAnimation = null;
    this.cameraTargetModel = null;
    this.cameraTargetBoneName = "\u5168\u3066\u306E\u89AA";
    this.cameraFollowSmoothing = 0;
    this.cameraFollowSeeded = false;
    this.cameraFollowPos = new Vec3(0, 0, 0);
    this.cameraTargetOffset = new Vec3(0, 0, 0);
    this.lastFrameTime = performance.now();
    this.frameIntervals = new Float32Array(_Engine.STATS_WINDOW);
    this.frameIntervalWrite = 0;
    this.frameIntervalFilled = 0;
    this.lastStatsCompute = performance.now();
    this.stats = {
      fps: 0,
      frameTime: 0,
      frameTimeMax: 0,
      fps1PercentLow: 0,
      cpuAnimMs: 0,
      cpuPhysicsMs: 0,
      cpuRenderMs: 0,
      jitter: 0
    };
    this.animationFrameId = null;
    this.renderLoopCallback = null;
    this.colorGrading = {
      shadows: new Vec3(NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL),
      midtones: new Vec3(NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL),
      highlights: new Vec3(NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL, NEUTRAL_GRADE_CHANNEL),
      contrast: DEFAULT_COLOR_GRADING.contrast,
      saturation: DEFAULT_COLOR_GRADING.saturation
    };
    this.outlineEnabled = false;
    this.fixedRenderSize = null;
    this.cpuAnimMs = 0;
    this.cpuPhysicsMs = 0;
    this.cpuRenderMs = 0;
    this.frameAnimMsRaw = 0;
    this.framePhysicsMsRaw = 0;
    this.shadowMapPopulated = true;
    this.shadowLightVPDirty = true;
    this.shadowCenter = new Vec3(0, 11, 0);
    this.handleCanvasDoubleClick = (event) => {
      if (!this.onRaycast || this.modelInstances.size === 0)
        return;
      const rect = this.canvas.getBoundingClientRect();
      this.performRaycast(event.clientX - rect.left, event.clientY - rect.top);
    };
    this.handleCanvasTouch = (event) => {
      if (!this.onRaycast || this.modelInstances.size === 0)
        return;
      event.preventDefault();
      const touch = event.changedTouches[0];
      if (!touch)
        return;
      const currentTime = Date.now();
      const timeDiff = currentTime - this.lastTouchTime;
      if (timeDiff < this.DOUBLE_TAP_DELAY) {
        const rect = this.canvas.getBoundingClientRect();
        const x = touch.clientX - rect.left;
        const y = touch.clientY - rect.top;
        this.performRaycast(x, y);
        this.lastTouchTime = 0;
      } else {
        this.lastTouchTime = currentTime;
      }
    };
    this.handleGizmoMouseDown = (e) => {
      if (!this.selectedBone || !this.camera || !this.device || e.button !== 0)
        return;
      const inst = this.modelInstances.get(this.selectedBone.modelName);
      if (!inst)
        return;
      const worldMats = inst.model.getWorldMatrices();
      const boneMat = worldMats[this.selectedBone.boneIndex];
      if (!boneMat)
        return;
      const bonePos = boneMat.getPosition();
      const boneWorldRot = boneMat.toQuat().normalize();
      const rect = this.canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      const ray = this.buildMouseRay(px, py);
      if (!ray)
        return;
      const gizmoSize = _Engine.GIZMO_WORLD_SIZE;
      const sphereR = gizmoSize * _Engine.GIZMO_AXIS_LENGTH * 1.05;
      const f = ray.origin.subtract(bonePos);
      const fd = f.dot(ray.dir);
      const rayInsideSphere = fd * fd - (f.dot(f) - sphereR * sphereR) >= 0;
      if (!rayInsideSphere)
        return;
      e.stopImmediatePropagation();
      e.preventDefault();
      const camPos = this.camera.getEyePosition();
      const dist = Math.max(0.01, bonePos.subtract(camPos).length());
      const worldPerPixel = dist * Math.tan(this.camera.fov * 0.5) * 2 / Math.max(1, this.canvas.clientHeight);
      const worldThreshold = _Engine.GIZMO_PICK_THRESHOLD_PX * worldPerPixel;
      const worldAxes = [
        this.rotateVec3ByQuat(new Vec3(1, 0, 0), boneWorldRot),
        this.rotateVec3ByQuat(new Vec3(0, 1, 0), boneWorldRot),
        this.rotateVec3ByQuat(new Vec3(0, 0, 1), boneWorldRot)
      ];
      const hit = this.hitTestGizmo(ray, bonePos, gizmoSize, worldThreshold, worldAxes);
      if (!hit)
        return;
      this.camera.setInputLocked(true);
      const parentIdx = inst.model.getSkeleton().bones[this.selectedBone.boneIndex].parentIndex;
      const parentWorldRot = parentIdx >= 0 && parentIdx < worldMats.length ? worldMats[parentIdx].toQuat().normalize() : Quat.identity();
      const parentWorldRotInv = parentWorldRot.clone().conjugate();
      const worldAxis = worldAxes[hit.axis];
      const basisU = hit.axis === 0 ? worldAxes[1] : hit.axis === 1 ? worldAxes[2] : worldAxes[0];
      const basisV = hit.axis === 0 ? worldAxes[2] : hit.axis === 1 ? worldAxes[0] : worldAxes[1];
      let initialAngle = 0;
      let initialAxisParam = 0;
      if (hit.kind === "ring") {
        const p = this.rayPlane(ray.origin, ray.dir, bonePos, worldAxis);
        if (p)
          initialAngle = this.angleInRingPlane(p, bonePos, basisU, basisV);
      } else {
        initialAxisParam = this.closestParamOnAxisLine(bonePos, worldAxis, ray.origin, ray.dir);
      }
      const initialLocalRot = inst.model.getBoneLocalRotation(this.selectedBone.boneIndex).clone();
      const initTrans = inst.model.getBoneLocalTranslation(this.selectedBone.boneIndex);
      const initialLocalTrans = new Vec3(initTrans.x, initTrans.y, initTrans.z);
      this.gizmoDrag = {
        kind: hit.kind,
        axis: hit.axis,
        bonePos,
        worldAxis,
        basisU,
        basisV,
        initialLocalRot,
        initialLocalTrans,
        parentWorldRot,
        parentWorldRotInv,
        initialAngle,
        initialAxisParam
      };
      if (this.onGizmoDrag) {
        this.onGizmoDrag({
          modelName: this.selectedBone.modelName,
          boneName: this.selectedBone.boneName,
          boneIndex: this.selectedBone.boneIndex,
          kind: hit.kind === "ring" ? "rotate" : "translate",
          localRotation: initialLocalRot.clone(),
          localTranslation: new Vec3(initialLocalTrans.x, initialLocalTrans.y, initialLocalTrans.z),
          phase: "start"
        });
      }
    };
    this.handleGizmoMouseMove = (e) => {
      const drag = this.gizmoDrag;
      if (!drag || !this.selectedBone || !this.camera)
        return;
      const inst = this.modelInstances.get(this.selectedBone.modelName);
      if (!inst)
        return;
      const rect = this.canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      const ray = this.buildMouseRay(px, py);
      if (!ray)
        return;
      let nextRot = drag.initialLocalRot;
      let nextTrans = drag.initialLocalTrans;
      if (drag.kind === "ring") {
        const p = this.rayPlane(ray.origin, ray.dir, drag.bonePos, drag.worldAxis);
        if (!p)
          return;
        const currentAngle = this.angleInRingPlane(p, drag.bonePos, drag.basisU, drag.basisV);
        const deltaAngle = currentAngle - drag.initialAngle;
        const qWorld = Quat.fromAxisAngle(drag.worldAxis, deltaAngle);
        const lNew = drag.parentWorldRotInv.multiply(qWorld).multiply(drag.parentWorldRot).multiply(drag.initialLocalRot);
        lNew.normalize();
        nextRot = lNew;
      } else {
        const tNow = this.closestParamOnAxisLine(drag.bonePos, drag.worldAxis, ray.origin, ray.dir);
        const deltaParam = tNow - drag.initialAxisParam;
        const worldDelta = drag.worldAxis.scale(deltaParam);
        const localDelta = this.rotateVec3ByQuat(worldDelta, drag.parentWorldRotInv);
        nextTrans = new Vec3(drag.initialLocalTrans.x + localDelta.x, drag.initialLocalTrans.y + localDelta.y, drag.initialLocalTrans.z + localDelta.z);
      }
      this.onGizmoDrag?.({
        modelName: this.selectedBone.modelName,
        boneName: this.selectedBone.boneName,
        boneIndex: this.selectedBone.boneIndex,
        kind: drag.kind === "ring" ? "rotate" : "translate",
        localRotation: nextRot,
        localTranslation: nextTrans
      });
    };
    this.handleGizmoMouseUp = () => {
      const drag = this.gizmoDrag;
      if (!drag)
        return;
      if (this.onGizmoDrag && this.selectedBone) {
        const inst = this.modelInstances.get(this.selectedBone.modelName);
        if (inst) {
          const finalRot = inst.model.getBoneLocalRotation(this.selectedBone.boneIndex).clone();
          const t = inst.model.getBoneLocalTranslation(this.selectedBone.boneIndex);
          const finalTrans = new Vec3(t.x, t.y, t.z);
          this.onGizmoDrag({
            modelName: this.selectedBone.modelName,
            boneName: this.selectedBone.boneName,
            boneIndex: this.selectedBone.boneIndex,
            kind: drag.kind === "ring" ? "rotate" : "translate",
            localRotation: finalRot,
            localTranslation: finalTrans,
            phase: "end"
          });
        }
      }
      this.gizmoDrag = null;
      this.camera?.setInputLocked(false);
    };
    this.canvas = canvas2;
    const d = DEFAULT_ENGINE_OPTIONS;
    this.world = {
      color: options?.world?.color ?? d.world.color,
      strength: options?.world?.strength ?? d.world.strength
    };
    this.sun = {
      color: options?.sun?.color ?? d.sun.color,
      strength: options?.sun?.strength ?? d.sun.strength,
      direction: options?.sun?.direction ?? d.sun.direction
    };
    this.cameraConfig = {
      distance: options?.camera?.distance ?? d.camera.distance,
      target: options?.camera?.target ?? d.camera.target,
      fov: options?.camera?.fov ?? d.camera.fov
    };
    this.onRaycast = options?.onRaycast;
    this.onGizmoDrag = options?.onGizmoDrag;
    this.bloomSettings = _Engine.mergeBloomDefaults(options?.bloom);
    this.viewTransform = _Engine.mergeViewTransformDefaults(options?.view);
    const bg = options?.background;
    this.backgroundColor = bg ? new Vec3(bg.x, bg.y, bg.z) : null;
  }
  /** Merge partial bloom with EEVEE defaults (same as constructor). */
  static mergeBloomDefaults(partial) {
    const d = DEFAULT_BLOOM_OPTIONS;
    const c = partial?.color;
    return {
      enabled: partial?.enabled ?? d.enabled,
      threshold: partial?.threshold ?? d.threshold,
      knee: partial?.knee ?? d.knee,
      radius: partial?.radius ?? d.radius,
      color: c ? new Vec3(c.x, c.y, c.z) : new Vec3(d.color.x, d.color.y, d.color.z),
      intensity: partial?.intensity ?? d.intensity,
      clamp: partial?.clamp ?? d.clamp
    };
  }
  static mergeViewTransformDefaults(partial) {
    const d = DEFAULT_VIEW_TRANSFORM;
    return {
      exposure: partial?.exposure ?? d.exposure,
      gamma: partial?.gamma ?? d.gamma,
      look: partial?.look ?? d.look
    };
  }
  /** Current bloom settings (Blender names; tint is a copied `Vec3`). */
  getBloomOptions() {
    const b = this.bloomSettings;
    return {
      enabled: b.enabled,
      threshold: b.threshold,
      knee: b.knee,
      radius: b.radius,
      color: new Vec3(b.color.x, b.color.y, b.color.z),
      intensity: b.intensity,
      clamp: b.clamp
    };
  }
  getViewTransformOptions() {
    const v = this.viewTransform;
    return { exposure: v.exposure, gamma: v.gamma, look: v.look };
  }
  /**
   * Color-grade the tonemapped scene (ASC CDL slope/offset/power + saturation).
   * The background layer is deliberately left ungraded — see the call site in
   * composite.ts. Uniforms-only: no pipeline rebuild, safe to call per frame
   * (e.g. from a slider drag).
   */
  setColorGrading(patch) {
    const g = this.colorGrading;
    if (patch.shadows)
      g.shadows = new Vec3(patch.shadows.x, patch.shadows.y, patch.shadows.z);
    if (patch.midtones)
      g.midtones = new Vec3(patch.midtones.x, patch.midtones.y, patch.midtones.z);
    if (patch.highlights)
      g.highlights = new Vec3(patch.highlights.x, patch.highlights.y, patch.highlights.z);
    if (patch.contrast !== void 0)
      g.contrast = patch.contrast;
    if (patch.saturation !== void 0)
      g.saturation = patch.saturation;
    if (this.device && this.compositeUniformBuffer)
      this.writeCompositeViewUniforms();
  }
  /** Current grade (for serialization into a scene descriptor). */
  getColorGrading() {
    const g = this.colorGrading;
    return {
      shadows: new Vec3(g.shadows.x, g.shadows.y, g.shadows.z),
      midtones: new Vec3(g.midtones.x, g.midtones.y, g.midtones.z),
      highlights: new Vec3(g.highlights.x, g.highlights.y, g.highlights.z),
      contrast: g.contrast,
      saturation: g.saturation
    };
  }
  setViewTransformOptions(patch) {
    const v = this.viewTransform;
    if (patch.exposure !== void 0)
      v.exposure = patch.exposure;
    if (patch.gamma !== void 0)
      v.gamma = patch.gamma;
    if (patch.look !== void 0)
      v.look = patch.look;
    if (this.device && this.compositeUniformBuffer) {
      this.writeCompositeViewUniforms();
    }
  }
  writeCompositeViewUniforms() {
    const v = this.viewTransform;
    const b = this.bloomSettings;
    const effIntensity = b.enabled ? b.intensity : 0;
    const u = this.compositeUniformData;
    u[0] = v.exposure;
    u[1] = 1 / Math.max(v.gamma, 1e-4);
    u[2] = 0;
    u[3] = 0;
    u[4] = b.color.x;
    u[5] = b.color.y;
    u[6] = b.color.z;
    u[7] = effIntensity;
    const bg = this.backgroundColor;
    u[8] = bg?.x ?? 0;
    u[9] = bg?.y ?? 0;
    u[10] = bg?.z ?? 0;
    u[11] = this.backdropEquirectView ? 2 : bg ? 1 : 0;
    u[25] = this.backgroundEffect ? 1 : 0;
    u[26] = this.canvas.width;
    u[27] = this.canvas.height;
    const g = this.colorGrading;
    const off = (c) => (c - NEUTRAL_GRADE_CHANNEL) * 0.5;
    const pow_ = (c) => Math.max(0.05, 1 - (c - NEUTRAL_GRADE_CHANNEL) * 1.5);
    const slope = (c) => Math.max(0, 1 + (c - NEUTRAL_GRADE_CHANNEL) * 1.5);
    u[28] = off(g.shadows.x);
    u[29] = off(g.shadows.y);
    u[30] = off(g.shadows.z);
    u[31] = g.contrast;
    u[32] = pow_(g.midtones.x);
    u[33] = pow_(g.midtones.y);
    u[34] = pow_(g.midtones.z);
    u[35] = g.saturation;
    u[36] = slope(g.highlights.x);
    u[37] = slope(g.highlights.y);
    u[38] = slope(g.highlights.z);
    const neutral = u[28] === 0 && u[29] === 0 && u[30] === 0 && u[32] === 1 && u[33] === 1 && u[34] === 1 && u[36] === 1 && u[37] === 1 && u[38] === 1 && g.contrast === 1 && g.saturation === 1;
    u[39] = neutral ? 0 : 1;
    this.device.queue.writeBuffer(this.compositeUniformBuffer, 0, u);
  }
  /**
   * Set the canvas background color (display-space sRGB, 0–1 per channel — the
   * same value a CSS background of that color shows, applied after tonemapping).
   * Pass null for a transparent canvas (the page/DOM shows through — e.g. when a
   * backdrop image layer sits behind the canvas). Applies on the next frame.
   * A 360 backdrop (setBackdropEquirect) takes precedence while set.
   */
  setBackgroundColor(color) {
    this.backgroundColor = color ? new Vec3(color.x, color.y, color.z) : null;
    if (this.device && this.compositeUniformBuffer)
      this.writeCompositeViewUniforms();
  }
  setOutlineEnabled(on) {
    this.outlineEnabled = on;
  }
  rebuildCompositeBindGroup() {
    if (!this.device || !this.hdrResolveTexture || !this.compositeBloomView)
      return;
    this.compositeBindGroup = this.device.createBindGroup({
      label: "composite bind group",
      layout: this.compositeBindGroupLayout,
      entries: [
        { binding: 0, resource: this.hdrResolveTexture.createView() },
        { binding: 1, resource: this.compositeBloomView },
        { binding: 2, resource: this.bloomSampler },
        { binding: 3, resource: { buffer: this.compositeUniformBuffer } },
        { binding: 4, resource: this.maskResolveView },
        { binding: 5, resource: this.filmicLutView },
        { binding: 6, resource: this.backdropEquirectView ?? this.fallbackEquirectView },
        { binding: 7, resource: { buffer: this.backgroundEffect?.paramsBuffer ?? this.bgParamsDummyBuffer } }
      ]
    });
  }
  /**
   * Set a 360° backdrop from an equirectangular (2:1) image — a PhotoDome-style
   * skybox at infinity, sampled per-pixel by view direction so it follows the
   * camera. Display-only: composited in display space behind the scene, it never
   * affects lighting, bloom, or tonemapping. Pass null to remove (the background
   * color, or transparency, takes over again).
   */
  setBackdropEquirect(source) {
    this.backdropEquirectTexture?.destroy();
    this.backdropEquirectTexture = null;
    this.backdropEquirectView = null;
    if (source && this.device) {
      let width = Math.max(1, "naturalWidth" in source ? source.naturalWidth : source.width);
      let height = Math.max(1, "naturalHeight" in source ? source.naturalHeight : source.height);
      let upload = source;
      const limit = this.device.limits.maxTextureDimension2D;
      if (width > limit || height > limit) {
        const scale = Math.min(limit / width, limit / height);
        const w = Math.max(1, Math.floor(width * scale));
        const h = Math.max(1, Math.floor(height * scale));
        const canvas2 = new OffscreenCanvas(w, h);
        const cx = canvas2.getContext("2d");
        cx.imageSmoothingQuality = "high";
        cx.drawImage(source, 0, 0, w, h);
        upload = canvas2;
        width = w;
        height = h;
      }
      const tex = this.device.createTexture({
        label: "backdrop equirect",
        size: [width, height],
        format: "rgba8unorm",
        usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST | GPUTextureUsage.RENDER_ATTACHMENT
      });
      this.device.queue.copyExternalImageToTexture({ source: upload }, { texture: tex }, [width, height]);
      this.backdropEquirectTexture = tex;
      this.backdropEquirectView = tex.createView();
    }
    this.rebuildCompositeBindGroup();
    if (this.device && this.compositeUniformBuffer)
      this.writeCompositeViewUniforms();
  }
  makeCompositePipeline(module, applyGamma, label) {
    return this.device.createRenderPipeline({
      label,
      layout: this.compositePipelineLayout,
      vertex: { module, entryPoint: "vs" },
      fragment: {
        module,
        entryPoint: "fs",
        constants: { APPLY_GAMMA: applyGamma ? 1 : 0 },
        targets: [{ format: this.presentationFormat }]
      },
      primitive: { topology: "triangle-list" }
    });
  }
  /**
   * Install a WGSL background effect (shadertoy-style) as a LAYER between the
   * base background and the scene: rendered per-pixel in the composite pass and
   * over-composited onto whichever base is active (solid color, 360 equirect,
   * or transparency) — its alpha lets the base show through, so a starfield is
   * stars over the user's background color. Display-space: never affects
   * lighting, bloom, or tonemapping, and is captured by offline export like any
   * background.
   *
   * `wgsl` must define:
   *
   *     fn background(ray: vec3f, uv: vec2f, time: f32) -> vec4f
   *
   * where `ray` is the pixel's normalized world-space view direction (LH, +Z
   * forward — what the skybox samples by), `uv` is 0..1 bottom-left origin,
   * `time` is seconds since apply, and `bgResolution()` gives the canvas size.
   * Return sRGB + alpha. Declared `params` arrive as `params.<name>` (number →
   * f32, Vec3 → vec3f) and are later tweaked without recompiling via
   * setBackgroundEffectParam.
   *
   * Compiles off the hot path (async pipelines): on failure the previous
   * background is KEPT and diagnostics are returned with line numbers relative
   * to the user's WGSL. Pass null to remove the effect.
   */
  async setBackgroundEffect(wgsl, params2) {
    if (!this.device)
      return { ok: false, diagnostics: ["setBackgroundEffect requires init() to have run"] };
    if (wgsl === null) {
      this.backgroundEffect?.paramsBuffer?.destroy();
      this.backgroundEffect = null;
      const module2 = this.device.createShaderModule({ label: "composite shader", code: buildCompositeShader(null) });
      this.compositePipelineIdentity = this.makeCompositePipeline(module2, false, "composite pipeline (gamma=1)");
      this.compositePipelineGamma = this.makeCompositePipeline(module2, true, "composite pipeline (gamma!=1)");
      this.rebuildCompositeBindGroup();
      this.writeCompositeViewUniforms();
      return { ok: true, diagnostics: [] };
    }
    const entries = Object.entries(params2 ?? {});
    const layout = /* @__PURE__ */ new Map();
    const fields = [];
    let cursor = 0;
    for (const [name, value] of entries) {
      if (!/^[a-zA-Z_][a-zA-Z0-9_]*$/.test(name)) {
        return { ok: false, diagnostics: [`invalid param name "${name}" (must be a WGSL identifier)`] };
      }
      const isVec = typeof value !== "number";
      const align = isVec ? 16 : 4;
      const offset = Math.ceil(cursor / align) * align;
      layout.set(name, { offset: offset / 4, comps: isVec ? 3 : 1 });
      fields.push(`  ${name}: ${isVec ? "vec3f" : "f32"},`);
      cursor = offset + (isVec ? 12 : 4);
    }
    const paramsData = new Float32Array(Math.max(4, Math.ceil(cursor / 16) * 4));
    for (const [name, value] of entries) {
      const slot = layout.get(name);
      if (typeof value === "number")
        paramsData[slot.offset] = value;
      else {
        paramsData[slot.offset] = value.x;
        paramsData[slot.offset + 1] = value.y;
        paramsData[slot.offset + 2] = value.z;
      }
    }
    const paramsDecl = entries.length ? `struct BgParams {
${fields.join("\n")}
}
@group(0) @binding(7) var<uniform> params: BgParams;
` : "";
    const source = buildCompositeShader({ wgsl, paramsDecl });
    const userLineOffset = source.slice(0, source.indexOf(wgsl)).split("\n").length - 1;
    this.device.pushErrorScope("validation");
    const module = this.device.createShaderModule({ label: "composite shader (bg effect)", code: source });
    const info = await module.getCompilationInfo();
    const scopeErr = await this.device.popErrorScope();
    const diagnostics = info.messages.filter((m) => m.type === "error").map((m) => `${Math.max(0, m.lineNum - userLineOffset)}:${m.linePos} ${m.message}`);
    if (diagnostics.length === 0 && scopeErr)
      diagnostics.push(scopeErr.message);
    if (diagnostics.length > 0)
      return { ok: false, diagnostics };
    let identity;
    let gamma;
    try {
      const make = (applyGamma, label) => this.device.createRenderPipelineAsync({
        label,
        layout: this.compositePipelineLayout,
        vertex: { module, entryPoint: "vs" },
        fragment: {
          module,
          entryPoint: "fs",
          constants: { APPLY_GAMMA: applyGamma ? 1 : 0 },
          targets: [{ format: this.presentationFormat }]
        },
        primitive: { topology: "triangle-list" }
      });
      [identity, gamma] = await Promise.all([
        make(false, "composite pipeline (bg effect, gamma=1)"),
        make(true, "composite pipeline (bg effect, gamma!=1)")
      ]);
    } catch (e) {
      return { ok: false, diagnostics: [e instanceof Error ? e.message : String(e)] };
    }
    this.backgroundEffect?.paramsBuffer?.destroy();
    let paramsBuffer = null;
    if (entries.length) {
      paramsBuffer = this.device.createBuffer({
        label: "bg effect params",
        size: paramsData.byteLength,
        usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
      });
      this.device.queue.writeBuffer(paramsBuffer, 0, paramsData);
    }
    this.backgroundEffect = { wgsl, paramLayout: layout, paramsBuffer, paramsData };
    this.compositePipelineIdentity = identity;
    this.compositePipelineGamma = gamma;
    this.bgEffectEpochMs = performance.now();
    this.rebuildCompositeBindGroup();
    this.writeCompositeViewUniforms();
    return { ok: true, diagnostics: [] };
  }
  /** Write one background-effect param (declared at setBackgroundEffect) — a
   *  uniform write, no recompile; the instant tier, like setStyleParam. */
  setBackgroundEffectParam(name, value) {
    const fx = this.backgroundEffect;
    if (!fx || !fx.paramsBuffer)
      return;
    const slot = fx.paramLayout.get(name);
    if (!slot)
      return;
    if (typeof value === "number")
      fx.paramsData[slot.offset] = value;
    else {
      fx.paramsData[slot.offset] = value.x;
      fx.paramsData[slot.offset + 1] = value.y;
      fx.paramsData[slot.offset + 2] = value.z;
    }
    this.device.queue.writeBuffer(fx.paramsBuffer, 0, fx.paramsData);
  }
  /** Patch bloom; GPU uniforms update immediately if `init()` has run. */
  setBloomOptions(patch) {
    const b = this.bloomSettings;
    if (patch.enabled !== void 0)
      b.enabled = patch.enabled;
    if (patch.threshold !== void 0)
      b.threshold = patch.threshold;
    if (patch.knee !== void 0)
      b.knee = patch.knee;
    if (patch.radius !== void 0)
      b.radius = patch.radius;
    if (patch.color !== void 0) {
      b.color.x = patch.color.x;
      b.color.y = patch.color.y;
      b.color.z = patch.color.z;
    }
    if (patch.intensity !== void 0)
      b.intensity = patch.intensity;
    if (patch.clamp !== void 0)
      b.clamp = patch.clamp;
    if (this.device && this.bloomBlitUniformBuffer) {
      this.writeBloomUniforms();
      this.writeCompositeViewUniforms();
    }
  }
  // EEVEE prefilter uniforms (blit stage) + upsample sample scale. Intensity/tint live in composite.
  writeBloomUniforms() {
    const b = this.bloomSettings;
    const bu = this.bloomBlitUniformData;
    bu[0] = b.threshold;
    bu[1] = b.knee * 0.5;
    bu[2] = b.clamp;
    bu[3] = 0;
    this.device.queue.writeBuffer(this.bloomBlitUniformBuffer, 0, bu);
    const us = this.bloomUpsampleUniformData;
    us[0] = Math.max(0.5, b.radius);
    us[1] = 0;
    us[2] = 0;
    us[3] = 0;
    this.device.queue.writeBuffer(this.bloomUpsampleUniformBuffer, 0, us);
  }
  // Step 1: Get WebGPU device and context
  async init() {
    const adapter = await navigator.gpu?.requestAdapter();
    if (!adapter)
      throw new Error("WebGPU is not supported in this browser.");
    const wantFeature = "rg11b10ufloat-renderable";
    const hasRg11b10 = adapter.features.has(wantFeature);
    const device = await adapter.requestDevice({
      requiredFeatures: hasRg11b10 ? [wantFeature] : []
    });
    if (!device) {
      throw new Error("WebGPU is not supported in this browser.");
    }
    this.device = device;
    if (hasRg11b10)
      this.hdrFormat = "rg11b10ufloat";
    const context = this.canvas.getContext("webgpu");
    if (!context) {
      throw new Error("Failed to get WebGPU context.");
    }
    this.context = context;
    this.presentationFormat = navigator.gpu.getPreferredCanvasFormat();
    this.context.configure({
      device: this.device,
      format: this.presentationFormat,
      alphaMode: "premultiplied"
    });
    this.setupCamera();
    this.setupLighting();
    this.createPipelines();
    this.setupResize();
    _Engine.instance = this;
  }
  // One-shot bake of EEVEE's combined BRDF LUT — DFG (bsdf_lut_frag.glsl) packed
  // with ltc_mag_ggx (eevee_lut.c) into a single 64×64 rgba8unorm texture:
  //   .rg = split-sum DFG   → F_brdf_*_scatter
  //   .ba = LTC magnitude   → ltc_brdf_scale_from_lut
  // One texture fetch per fragment replaces the previous 2–3 taps. rgba8unorm
  // (vs rgba16float) halves sample bandwidth; DFG/LTC values fit [0,1] cleanly.
  bakeBrdfLut() {
    if (BRDF_LUT_SIZE !== LTC_MAG_LUT_SIZE) {
      throw new Error("BRDF LUT bake requires DFG size == LTC size (both 64).");
    }
    const ltcTemp = this.device.createTexture({
      label: "LTC mag LUT (bake input)",
      size: [LTC_MAG_LUT_SIZE, LTC_MAG_LUT_SIZE],
      format: "rg16float",
      usage: GPUTextureUsage.COPY_DST | GPUTextureUsage.TEXTURE_BINDING
    });
    const n = LTC_MAG_LUT_DATA.length;
    const half = new Uint16Array(n);
    const f32 = new Float32Array(1);
    const u32 = new Uint32Array(f32.buffer);
    for (let i = 0; i < n; i++) {
      f32[0] = LTC_MAG_LUT_DATA[i];
      const x = u32[0];
      const sign = x >>> 16 & 32768;
      let exp = (x >>> 23 & 255) - 127 + 15;
      const mant = x & 8388607;
      if (exp <= 0) {
        half[i] = sign;
      } else if (exp >= 31) {
        half[i] = sign | 31744;
      } else {
        half[i] = sign | exp << 10 | mant >>> 13;
      }
    }
    this.device.queue.writeTexture({ texture: ltcTemp }, half, { bytesPerRow: LTC_MAG_LUT_SIZE * 4, rowsPerImage: LTC_MAG_LUT_SIZE }, { width: LTC_MAG_LUT_SIZE, height: LTC_MAG_LUT_SIZE, depthOrArrayLayers: 1 });
    this.brdfLutTexture = this.device.createTexture({
      label: "BRDF LUT (DFG + LTC packed)",
      size: [BRDF_LUT_SIZE, BRDF_LUT_SIZE],
      format: "rgba8unorm",
      usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
    });
    this.brdfLutView = this.brdfLutTexture.createView();
    const module = this.device.createShaderModule({ label: "BRDF LUT bake", code: BRDF_LUT_BAKE_WGSL });
    const pipeline = this.device.createRenderPipeline({
      label: "BRDF LUT bake pipeline",
      layout: "auto",
      vertex: { module, entryPoint: "vs" },
      fragment: { module, entryPoint: "fs", targets: [{ format: "rgba8unorm" }] },
      primitive: { topology: "triangle-list" }
    });
    const bakeBindGroup = this.device.createBindGroup({
      label: "BRDF LUT bake bind group",
      layout: pipeline.getBindGroupLayout(0),
      entries: [{ binding: 0, resource: ltcTemp.createView() }]
    });
    const enc = this.device.createCommandEncoder({ label: "BRDF LUT bake encoder" });
    const pass = enc.beginRenderPass({
      colorAttachments: [
        { view: this.brdfLutView, clearValue: { r: 0, g: 0, b: 0, a: 1 }, loadOp: "clear", storeOp: "store" }
      ]
    });
    pass.setPipeline(pipeline);
    pass.setBindGroup(0, bakeBindGroup);
    pass.draw(3, 1, 0, 0);
    pass.end();
    this.device.queue.submit([enc.finish()]);
    ltcTemp.destroy();
  }
  // Bake the Blender 3.6 Filmic MHC tone curve into a WIDTH×1 r16float LUT sampled by the
  // composite pass. The 14 anchors are the same as the old inline array; we fit a monotone
  // cubic (Fritsch–Carlson) through them so the curve is C1-continuous (no Mach banding in
  // smooth gradients) while still passing through every anchor (look preserved) and staying
  // monotone (no tonemap overshoot/ringing). Domain is uniform in log2 space: anchor k sits
  // at t=k, k=0..13 (t = log2(linear)+10). See composite.ts::filmic for the sampling map.
  bakeFilmicLut() {
    const anchors = [
      28e-4,
      68e-4,
      0.0151,
      0.0313,
      0.061,
      0.112,
      0.192,
      0.306,
      0.459,
      0.631,
      0.82,
      0.907,
      0.962,
      0.989
    ];
    const n = anchors.length;
    const d = new Array(n - 1);
    for (let k = 0; k < n - 1; k++)
      d[k] = anchors[k + 1] - anchors[k];
    const m = new Array(n);
    m[0] = d[0];
    m[n - 1] = d[n - 2];
    for (let k = 1; k < n - 1; k++)
      m[k] = (d[k - 1] + d[k]) * 0.5;
    for (let k = 0; k < n - 1; k++) {
      if (d[k] === 0) {
        m[k] = 0;
        m[k + 1] = 0;
        continue;
      }
      const a = m[k] / d[k];
      const b = m[k + 1] / d[k];
      const s = a * a + b * b;
      if (s > 9) {
        const tau = 3 / Math.sqrt(s);
        m[k] = tau * a * d[k];
        m[k + 1] = tau * b * d[k];
      }
    }
    const W2 = _Engine.FILMIC_LUT_WIDTH;
    const values = new Float32Array(W2);
    for (let j = 0; j < W2; j++) {
      const t = (n - 1) * j / (W2 - 1);
      const k = Math.min(Math.floor(t), n - 2);
      const s = t - k;
      const s2 = s * s;
      const s3 = s2 * s;
      const h00 = 2 * s3 - 3 * s2 + 1;
      const h10 = s3 - 2 * s2 + s;
      const h01 = -2 * s3 + 3 * s2;
      const h11 = s3 - s2;
      values[j] = h00 * anchors[k] + h10 * m[k] + h01 * anchors[k + 1] + h11 * m[k + 1];
    }
    const half = new Uint16Array(W2);
    const f32 = new Float32Array(1);
    const u32 = new Uint32Array(f32.buffer);
    for (let j = 0; j < W2; j++) {
      f32[0] = values[j];
      const x = u32[0];
      const sign = x >>> 16 & 32768;
      const exp = (x >>> 23 & 255) - 127 + 15;
      const mant = x & 8388607;
      if (exp <= 0) {
        half[j] = sign;
      } else if (exp >= 31) {
        half[j] = sign | 31744;
      } else {
        half[j] = sign | exp << 10 | mant >>> 13;
      }
    }
    this.filmicLutTexture = this.device.createTexture({
      label: "Filmic tone LUT",
      size: [W2, 1],
      format: "r16float",
      usage: GPUTextureUsage.COPY_DST | GPUTextureUsage.TEXTURE_BINDING
    });
    this.filmicLutView = this.filmicLutTexture.createView();
    this.device.queue.writeTexture({ texture: this.filmicLutTexture }, half, { bytesPerRow: W2 * 2, rowsPerImage: 1 }, { width: W2, height: 1, depthOrArrayLayers: 1 });
  }
  createRenderPipeline(config) {
    const targets = config.fragmentTargets ?? (config.fragmentTarget ? [config.fragmentTarget] : void 0);
    return this.device.createRenderPipeline({
      label: config.label,
      layout: config.layout,
      vertex: {
        module: config.shaderModule,
        buffers: config.vertexBuffers
      },
      fragment: targets ? {
        module: config.shaderModule,
        entryPoint: config.fragmentEntryPoint,
        targets
      } : void 0,
      primitive: { cullMode: config.cullMode ?? "none" },
      depthStencil: config.depthStencil,
      multisample: config.multisample ?? { count: _Engine.MULTISAMPLE_COUNT }
    });
  }
  createPipelines() {
    this.materialSampler = this.device.createSampler({
      magFilter: "linear",
      minFilter: "linear",
      mipmapFilter: "linear",
      addressModeU: "repeat",
      addressModeV: "repeat"
    });
    this.fallbackMaterialTexture = this.device.createTexture({
      label: "fallback material texture (1x1 white)",
      size: [1, 1],
      format: "rgba8unorm-srgb",
      usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST
    });
    this.device.queue.writeTexture({ texture: this.fallbackMaterialTexture }, new Uint8Array([255, 255, 255, 255]), { bytesPerRow: 4 }, [1, 1]);
    const TOON_H = 64;
    const toonData = new Uint8Array(TOON_H * 4);
    for (let y = 0; y < TOON_H; y++) {
      const v = y / (TOON_H - 1);
      const t = Math.min(1, Math.max(0, (v - 0.5) / 0.1));
      const s = t * t * (3 - 2 * t);
      toonData[y * 4 + 0] = Math.round(255 - s * (255 - 196));
      toonData[y * 4 + 1] = Math.round(255 - s * (255 - 186));
      toonData[y * 4 + 2] = Math.round(255 - s * (255 - 205));
      toonData[y * 4 + 3] = 255;
    }
    this.defaultToonRampTexture = this.device.createTexture({
      label: "default toon ramp (1x64)",
      size: [1, TOON_H],
      format: "rgba8unorm-srgb",
      usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST
    });
    this.device.queue.writeTexture({ texture: this.defaultToonRampTexture }, toonData, { bytesPerRow: 4 }, [1, TOON_H]);
    const fullVertexBuffers = [
      {
        arrayStride: 8 * 4,
        attributes: [
          { shaderLocation: 0, offset: 0, format: "float32x3" },
          { shaderLocation: 1, offset: 3 * 4, format: "float32x3" },
          { shaderLocation: 2, offset: 6 * 4, format: "float32x2" }
        ]
      },
      {
        arrayStride: 4 * 2,
        attributes: [{ shaderLocation: 3, offset: 0, format: "uint16x4" }]
      },
      {
        arrayStride: 4,
        attributes: [{ shaderLocation: 4, offset: 0, format: "unorm8x4" }]
      }
    ];
    const outlineVertexBuffers = [
      {
        arrayStride: 8 * 4,
        attributes: [
          { shaderLocation: 0, offset: 0, format: "float32x3" },
          { shaderLocation: 1, offset: 3 * 4, format: "float32x3" },
          // uv — the outline FS alpha-tests the diffuse texture (babylon-mmd parity)
          { shaderLocation: 2, offset: 6 * 4, format: "float32x2" }
        ]
      },
      {
        arrayStride: 4 * 2,
        attributes: [{ shaderLocation: 3, offset: 0, format: "uint16x4" }]
      },
      {
        arrayStride: 4,
        attributes: [{ shaderLocation: 4, offset: 0, format: "unorm8x4" }]
      }
    ];
    const standardBlend = {
      format: this.hdrFormat,
      blend: {
        color: {
          srcFactor: "src-alpha",
          dstFactor: "one-minus-src-alpha",
          operation: "add"
        },
        alpha: {
          srcFactor: "one",
          dstFactor: "one-minus-src-alpha",
          operation: "add"
        }
      }
    };
    const maskBlend = {
      format: _Engine.BLOOM_MASK_FORMAT,
      blend: {
        color: { srcFactor: "src-alpha", dstFactor: "one-minus-src-alpha", operation: "add" },
        alpha: { srcFactor: "one", dstFactor: "one-minus-src-alpha", operation: "add" }
      }
    };
    const sceneTargets = [standardBlend, maskBlend];
    this.sceneTargets = sceneTargets;
    this.fullVertexBufferLayouts = fullVertexBuffers;
    this.mainPerFrameBindGroupLayout = this.device.createBindGroupLayout({
      label: "main per-frame bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, sampler: {} },
        { binding: 3, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "depth" } },
        { binding: 4, visibility: GPUShaderStage.FRAGMENT, sampler: { type: "comparison" } },
        { binding: 5, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 9, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "float" } }
      ]
    });
    this.mainPerInstanceBindGroupLayout = this.device.createBindGroupLayout({
      label: "main per-instance bind group layout",
      // FRAGMENT visibility: the eye shader reads the 頭 bone's skinning
      // matrix for its rear-view gate.
      entries: [
        {
          binding: 0,
          visibility: GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT,
          buffer: { type: "read-only-storage" }
        }
      ]
    });
    this.mainPerMaterialBindGroupLayout = this.device.createBindGroupLayout({
      label: "main per-material bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        { binding: 3, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        // StyleUniforms for compiled graph shaders (adjust-tier sliders). Hand-written
        // presets simply don't declare it — a layout may carry bindings a shader ignores.
        { binding: 4, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }
      ]
    });
    this.zeroStyleBuffer = this.device.createBuffer({
      label: "style uniforms (zero)",
      size: 256,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    const mainPipelineLayout = this.device.createPipelineLayout({
      label: "main pipeline layout",
      bindGroupLayouts: [
        this.mainPerFrameBindGroupLayout,
        this.mainPerInstanceBindGroupLayout,
        this.mainPerMaterialBindGroupLayout
      ]
    });
    this.mainPipelineLayout = mainPipelineLayout;
    const neutral = compileGraph(DEFAULT_GRAPH, { renderClass: "auto", alphaMode: "opaque" });
    if (!neutral.ok)
      throw new Error("failed to compile the neutral default graph");
    const neutralModule = this.device.createShaderModule({ label: "neutral base (default graph)", code: neutral.wgsl });
    this.neutralPipeline = this.createRenderPipeline({
      label: "neutral base pipeline",
      layout: mainPipelineLayout,
      shaderModule: neutralModule,
      vertexBuffers: fullVertexBuffers,
      fragmentTargets: sceneTargets,
      cullMode: "none",
      depthStencil: {
        format: "depth24plus-stencil8",
        depthWriteEnabled: true,
        depthCompare: "less-equal"
      }
    });
    this.neutralPipelineNoDepthWrite = this.createRenderPipeline({
      label: "neutral base pipeline (no depth write)",
      layout: mainPipelineLayout,
      shaderModule: neutralModule,
      vertexBuffers: fullVertexBuffers,
      fragmentTargets: sceneTargets,
      cullMode: "none",
      depthStencil: {
        format: "depth24plus-stencil8",
        depthWriteEnabled: false,
        depthCompare: "less-equal"
      }
    });
    const prepassModule = this.device.createShaderModule({
      label: "transparent depth prepass",
      code: TRANSPARENT_DEPTH_PREPASS_WGSL
    });
    this.transparentDepthPrepassPipeline = this.device.createRenderPipeline({
      label: "transparent depth prepass",
      layout: mainPipelineLayout,
      vertex: { module: prepassModule, entryPoint: "vs", buffers: fullVertexBuffers },
      fragment: {
        module: prepassModule,
        entryPoint: "fs",
        targets: sceneTargets.map((t) => ({ format: t.format, writeMask: 0 }))
      },
      primitive: { cullMode: "none" },
      multisample: { count: _Engine.MULTISAMPLE_COUNT },
      depthStencil: {
        format: "depth24plus-stencil8",
        depthWriteEnabled: true,
        depthCompare: "less-equal"
      }
    });
    this.shadowLightVPBuffer = this.device.createBuffer({
      size: 64,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    const shadowBindGroupLayout = this.device.createBindGroupLayout({
      label: "shadow depth bind layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.VERTEX, buffer: { type: "uniform" } },
        { binding: 1, visibility: GPUShaderStage.VERTEX, buffer: { type: "read-only-storage" } },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, sampler: {} }
      ]
    });
    const shadowShader = this.device.createShaderModule({
      label: "shadow depth",
      code: SHADOW_DEPTH_SHADER_WGSL
    });
    this.shadowDepthPipeline = this.device.createRenderPipeline({
      label: "shadow depth pipeline",
      // Group 1 is the main pass's per-material layout so each shadow draw can
      // rebind the draw call's existing material bind group for the alpha test.
      layout: this.device.createPipelineLayout({
        bindGroupLayouts: [shadowBindGroupLayout, this.mainPerMaterialBindGroupLayout]
      }),
      vertex: { module: shadowShader, entryPoint: "vs", buffers: fullVertexBuffers },
      fragment: { module: shadowShader, entryPoint: "fs", targets: [] },
      primitive: { cullMode: "none" },
      depthStencil: {
        format: "depth32float",
        depthWriteEnabled: true,
        depthCompare: "less-equal",
        depthBias: 2,
        depthBiasSlopeScale: 1.5,
        depthBiasClamp: 0
      }
    });
    this.shadowComparisonSampler = this.device.createSampler({
      compare: "less",
      magFilter: "linear",
      minFilter: "linear"
    });
    this.shadowMapTexture = this.device.createTexture({
      label: "shadow map",
      size: [_Engine.SHADOW_MAP_SIZE, _Engine.SHADOW_MAP_SIZE],
      format: "depth32float",
      usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
    });
    this.shadowMapDepthView = this.shadowMapTexture.createView();
    this.bakeBrdfLut();
    this.bakeFilmicLut();
    this.perFrameBindGroup = this.device.createBindGroup({
      label: "main per-frame bind group",
      layout: this.mainPerFrameBindGroupLayout,
      entries: [
        { binding: 0, resource: { buffer: this.cameraUniformBuffer } },
        { binding: 1, resource: { buffer: this.lightUniformBuffer } },
        { binding: 2, resource: this.materialSampler },
        { binding: 3, resource: this.shadowMapDepthView },
        { binding: 4, resource: this.shadowComparisonSampler },
        { binding: 5, resource: { buffer: this.shadowLightVPBuffer } },
        { binding: 9, resource: this.brdfLutView }
      ]
    });
    this.groundShadowBindGroupLayout = this.device.createBindGroupLayout({
      label: "ground shadow layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "depth" } },
        { binding: 3, visibility: GPUShaderStage.FRAGMENT, sampler: { type: "comparison" } },
        { binding: 4, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 5, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }
      ]
    });
    const groundShadowShader = this.device.createShaderModule({
      label: "ground shadow",
      code: GROUND_SHADOW_SHADER_WGSL
    });
    this.groundShadowPipeline = this.createRenderPipeline({
      label: "ground shadow pipeline",
      layout: this.device.createPipelineLayout({ bindGroupLayouts: [this.groundShadowBindGroupLayout] }),
      shaderModule: groundShadowShader,
      // Slot 0 only — the ground has no skinning, and declaring the full
      // 3-slot layout while renderGround binds one buffer is a WebGPU
      // validation error that invalidates the whole command buffer.
      vertexBuffers: [fullVertexBuffers[0]],
      fragmentTargets: sceneTargets,
      cullMode: "back",
      depthStencil: { format: "depth24plus-stencil8", depthWriteEnabled: true, depthCompare: "less-equal" }
    });
    this.outlinePerFrameBindGroupLayout = this.device.createBindGroupLayout({
      label: "outline per-frame bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, sampler: { type: "filtering" } }
      ]
    });
    this.outlinePerMaterialBindGroupLayout = this.device.createBindGroupLayout({
      label: "outline per-material bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.VERTEX | GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "float" } }
      ]
    });
    const outlinePipelineLayout = this.device.createPipelineLayout({
      label: "outline pipeline layout",
      bindGroupLayouts: [
        this.outlinePerFrameBindGroupLayout,
        this.mainPerInstanceBindGroupLayout,
        this.outlinePerMaterialBindGroupLayout
      ]
    });
    this.outlinePerFrameBindGroup = this.device.createBindGroup({
      label: "outline per-frame bind group",
      layout: this.outlinePerFrameBindGroupLayout,
      entries: [
        { binding: 0, resource: { buffer: this.cameraUniformBuffer } },
        { binding: 1, resource: this.materialSampler }
      ]
    });
    const outlineShaderModule = this.device.createShaderModule({
      label: "outline shaders",
      code: OUTLINE_SHADER_WGSL
    });
    this.outlinePipeline = this.createRenderPipeline({
      label: "outline pipeline",
      layout: outlinePipelineLayout,
      shaderModule: outlineShaderModule,
      vertexBuffers: outlineVertexBuffers,
      fragmentTargets: sceneTargets,
      cullMode: "back",
      depthStencil: {
        format: "depth24plus-stencil8",
        // babylon-mmd draws outlines WITH depth write (its _afterRenderingMesh
        // forces setDepthWrite(true)); the constant bias below still makes
        // hulls lose depth ties against their own near-coplanar geometry.
        depthWriteEnabled: true,
        depthCompare: "less-equal",
        // CONFIRMED fix (bisected live via setOutlineEnabled): hull fragments
        // carry their surface's exact depth, so against this model's paired
        // near-coplanar skirt layers the hulls WON depth ties in patches —
        // the black shapes on the dress. A small constant bias makes hulls lose
        // every tie; silhouette rims compare against the far background and are
        // unaffected. No slope term — slope explodes at silhouettes and would
        // erase the rims themselves (previous regression).
        depthBias: 4,
        depthBiasSlopeScale: 0,
        depthBiasClamp: 0,
        // Skip fragments where the eye stamped stencil=EYE_VALUE. Those pixels are owned by
        // the see-through-hair blend (hair-over-eyes), so letting the outline's near-black
        // edge color overwrite them would re-introduce the dark almond we just killed.
        stencilFront: { compare: "not-equal", failOp: "keep", depthFailOp: "keep", passOp: "keep" },
        stencilBack: { compare: "not-equal", failOp: "keep", depthFailOp: "keep", passOp: "keep" },
        stencilReadMask: 255,
        stencilWriteMask: 0
      }
    });
    const selectionMaskPipelineLayout = this.device.createPipelineLayout({
      label: "selection mask pipeline layout",
      bindGroupLayouts: [this.outlinePerFrameBindGroupLayout, this.mainPerInstanceBindGroupLayout]
    });
    const selectionMaskShaderModule = this.device.createShaderModule({
      label: "selection mask shader",
      code: SELECTION_MASK_SHADER_WGSL
    });
    this.selectionMaskPipeline = this.device.createRenderPipeline({
      label: "selection mask pipeline",
      layout: selectionMaskPipelineLayout,
      vertex: { module: selectionMaskShaderModule, entryPoint: "vs", buffers: outlineVertexBuffers },
      fragment: {
        module: selectionMaskShaderModule,
        entryPoint: "fs",
        targets: [{ format: "r8unorm" }]
      },
      primitive: { cullMode: "none" },
      // Single-sample, no depth (depth-always via not attaching a depth buffer at all).
      multisample: { count: 1 }
    });
    this.selectionEdgeBindGroupLayout = this.device.createBindGroupLayout({
      label: "selection edge bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "float" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, sampler: { type: "filtering" } },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }
      ]
    });
    const selectionEdgePipelineLayout = this.device.createPipelineLayout({
      label: "selection edge pipeline layout",
      bindGroupLayouts: [this.selectionEdgeBindGroupLayout]
    });
    const selectionEdgeShaderModule = this.device.createShaderModule({
      label: "selection edge shader",
      code: SELECTION_EDGE_SHADER_WGSL
    });
    this.selectionEdgePipeline = this.device.createRenderPipeline({
      label: "selection edge pipeline",
      layout: selectionEdgePipelineLayout,
      vertex: { module: selectionEdgeShaderModule, entryPoint: "vs" },
      fragment: {
        module: selectionEdgeShaderModule,
        entryPoint: "fs",
        targets: [
          {
            format: this.presentationFormat,
            blend: {
              color: { srcFactor: "src-alpha", dstFactor: "one-minus-src-alpha", operation: "add" },
              alpha: { srcFactor: "one", dstFactor: "one-minus-src-alpha", operation: "add" }
            }
          }
        ]
      },
      primitive: { topology: "triangle-list" },
      multisample: { count: 1 }
    });
    this.selectionSampler = this.device.createSampler({
      label: "selection sampler",
      magFilter: "linear",
      minFilter: "linear"
    });
    this.selectionEdgeUniformBuffer = this.device.createBuffer({
      label: "selection edge uniforms",
      size: 16,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(this.selectionEdgeUniformBuffer, 0, new Float32Array([5, 0, 0, 0]));
    this.setupGizmo();
    this.bloomSampler = this.device.createSampler({
      label: "bloom sampler",
      magFilter: "linear",
      minFilter: "linear",
      addressModeU: "clamp-to-edge",
      addressModeV: "clamp-to-edge"
    });
    this.bloomBlitUniformBuffer = this.device.createBuffer({
      label: "bloom blit uniforms",
      size: 16,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.bloomUpsampleUniformBuffer = this.device.createBuffer({
      label: "bloom upsample uniforms",
      size: 16,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.bloomBlitBindGroupLayout = this.device.createBindGroupLayout({
      label: "bloom blit layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "unfilterable-float" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "unfilterable-float" } }
      ]
    });
    this.bloomDownsampleBindGroupLayout = this.device.createBindGroupLayout({
      label: "bloom downsample layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, sampler: {} }
      ]
    });
    this.bloomUpsampleBindGroupLayout = this.device.createBindGroupLayout({
      label: "bloom upsample layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        // coarser-mip accumulator
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        // matching downsample mip (base add)
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, sampler: {} },
        { binding: 3, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }
      ]
    });
    const bloomBlitShader = this.device.createShaderModule({
      label: "bloom blit (Karis prefilter)",
      code: BLOOM_BLIT_SHADER_WGSL
    });
    const bloomDownsampleShader = this.device.createShaderModule({
      label: "bloom downsample 13-tap",
      code: BLOOM_DOWNSAMPLE_SHADER_WGSL
    });
    const bloomUpsampleShader = this.device.createShaderModule({
      label: "bloom upsample 9-tap tent",
      code: BLOOM_UPSAMPLE_SHADER_WGSL
    });
    const bloomBlitLayout = this.device.createPipelineLayout({ bindGroupLayouts: [this.bloomBlitBindGroupLayout] });
    const bloomDownLayout = this.device.createPipelineLayout({
      bindGroupLayouts: [this.bloomDownsampleBindGroupLayout]
    });
    const bloomUpLayout = this.device.createPipelineLayout({ bindGroupLayouts: [this.bloomUpsampleBindGroupLayout] });
    this.bloomBlitPipeline = this.device.createRenderPipeline({
      label: "bloom blit pipeline",
      layout: bloomBlitLayout,
      vertex: { module: bloomBlitShader, entryPoint: "vs" },
      fragment: { module: bloomBlitShader, entryPoint: "fs", targets: [{ format: this.hdrFormat }] },
      primitive: { topology: "triangle-list" }
    });
    this.bloomDownsamplePipeline = this.device.createRenderPipeline({
      label: "bloom downsample pipeline",
      layout: bloomDownLayout,
      vertex: { module: bloomDownsampleShader, entryPoint: "vs" },
      fragment: { module: bloomDownsampleShader, entryPoint: "fs", targets: [{ format: this.hdrFormat }] },
      primitive: { topology: "triangle-list" }
    });
    this.bloomUpsamplePipeline = this.device.createRenderPipeline({
      label: "bloom upsample pipeline",
      layout: bloomUpLayout,
      vertex: { module: bloomUpsampleShader, entryPoint: "vs" },
      fragment: { module: bloomUpsampleShader, entryPoint: "fs", targets: [{ format: this.hdrFormat }] },
      primitive: { topology: "triangle-list" }
    });
    this.compositeUniformBuffer = this.device.createBuffer({
      label: "composite view uniforms",
      // 10 × vec4f: (exposure, invGamma, _, _) · (bloom tint, intensity) ·
      // (bg rgb, mode) · camera right/up/forward basis for the 360 skybox ray ·
      // (time, _, canvas width, canvas height) for user background effects ·
      // three grade vectors (CDL offset+contrast, power+saturation, slope+flag).
      size: 160,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.bgParamsDummyBuffer = this.device.createBuffer({
      label: "bg effect params (dummy)",
      size: 16,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.compositeBindGroupLayout = this.device.createBindGroupLayout({
      label: "composite bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, texture: { sampleType: "unfilterable-float" } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        { binding: 2, visibility: GPUShaderStage.FRAGMENT, sampler: {} },
        { binding: 3, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } },
        // Aux mask/alpha texture — composite reads .g to reconstruct the alpha that
        // used to live in the HDR target before the rg11b10ufloat switch.
        { binding: 4, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        // Filmic tone LUT (r16float, filterable) — sampled with the binding-2 sampler.
        { binding: 5, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        // 360 backdrop equirect (PhotoDome-style skybox) — 1×1 fallback when unset.
        { binding: 6, visibility: GPUShaderStage.FRAGMENT, texture: {} },
        // User background-effect params — dummy buffer when no effect is set. The
        // layout is explicit, so the base shader legally ignores the binding.
        { binding: 7, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }
      ]
    });
    this.fallbackEquirectTexture = this.device.createTexture({
      label: "equirect fallback",
      size: [1, 1],
      format: "rgba8unorm",
      usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST
    });
    this.fallbackEquirectView = this.fallbackEquirectTexture.createView();
    this.compositePipelineLayout = this.device.createPipelineLayout({
      bindGroupLayouts: [this.compositeBindGroupLayout]
    });
    const compositeShader = this.device.createShaderModule({
      label: "composite shader",
      code: buildCompositeShader(null)
    });
    this.compositePipelineIdentity = this.makeCompositePipeline(compositeShader, false, "composite pipeline (gamma=1)");
    this.compositePipelineGamma = this.makeCompositePipeline(compositeShader, true, "composite pipeline (gamma!=1)");
    const roStorage = { type: "read-only-storage" };
    this.morphComputeBindGroupLayout = this.device.createBindGroupLayout({
      label: "morph compute bind group layout",
      entries: [
        { binding: 0, visibility: GPUShaderStage.COMPUTE, buffer: roStorage },
        { binding: 1, visibility: GPUShaderStage.COMPUTE, buffer: roStorage },
        { binding: 2, visibility: GPUShaderStage.COMPUTE, buffer: roStorage },
        { binding: 3, visibility: GPUShaderStage.COMPUTE, buffer: roStorage },
        { binding: 4, visibility: GPUShaderStage.COMPUTE, buffer: roStorage },
        { binding: 5, visibility: GPUShaderStage.COMPUTE, buffer: { type: "storage" } },
        { binding: 6, visibility: GPUShaderStage.COMPUTE, buffer: { type: "uniform" } }
      ]
    });
    this.morphComputePipeline = this.device.createComputePipeline({
      label: "morph compute pipeline",
      layout: this.device.createPipelineLayout({ bindGroupLayouts: [this.morphComputeBindGroupLayout] }),
      compute: {
        module: this.device.createShaderModule({ label: "morph compute shader", code: MORPH_COMPUTE_WGSL }),
        entryPoint: "cs"
      }
    });
    this.bloomPassDescriptor = {
      label: "bloom pass",
      colorAttachments: [
        {
          view: void 0,
          clearValue: { r: 0, g: 0, b: 0, a: 0 },
          loadOp: "clear",
          storeOp: "store"
        }
      ]
    };
    const pickShaderModule = this.device.createShaderModule({
      label: "pick shader",
      code: PICK_SHADER_WGSL
    });
    this.pickPerFrameBindGroupLayout = this.device.createBindGroupLayout({
      label: "pick per-frame layout",
      entries: [{ binding: 0, visibility: GPUShaderStage.VERTEX, buffer: { type: "uniform" } }]
    });
    this.pickPerInstanceBindGroupLayout = this.device.createBindGroupLayout({
      label: "pick per-instance layout",
      entries: [{ binding: 0, visibility: GPUShaderStage.VERTEX, buffer: { type: "read-only-storage" } }]
    });
    this.pickPerMaterialBindGroupLayout = this.device.createBindGroupLayout({
      label: "pick per-material layout",
      entries: [{ binding: 0, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }]
    });
    const pickPipelineLayout = this.device.createPipelineLayout({
      label: "pick pipeline layout",
      bindGroupLayouts: [
        this.pickPerFrameBindGroupLayout,
        this.pickPerInstanceBindGroupLayout,
        this.pickPerMaterialBindGroupLayout
      ]
    });
    this.pickPerFrameBindGroup = this.device.createBindGroup({
      label: "pick per-frame bind group",
      layout: this.pickPerFrameBindGroupLayout,
      entries: [{ binding: 0, resource: { buffer: this.cameraUniformBuffer } }]
    });
    this.pickPipeline = this.device.createRenderPipeline({
      label: "pick pipeline",
      layout: pickPipelineLayout,
      vertex: { module: pickShaderModule, buffers: fullVertexBuffers },
      fragment: {
        module: pickShaderModule,
        targets: [{ format: "rgba8unorm" }]
      },
      primitive: { cullMode: "none" },
      depthStencil: {
        format: "depth24plus",
        depthWriteEnabled: true,
        depthCompare: "less-equal"
      }
    });
    this.pickReadbackBuffer = this.device.createBuffer({
      label: "pick readback",
      size: 256,
      usage: GPUBufferUsage.COPY_DST | GPUBufferUsage.MAP_READ
    });
  }
  // Step 3: Setup canvas resize handling.
  // The observer only flags the resize; render() applies it at the top of the next
  // frame. Resizing inside the RO callback (post-layout) clears the canvas buffer
  // after the frame's rAF draw already ran, so during continuous drags (resizable
  // panels) every paint showed a stale-aspect or cleared buffer — one frame behind,
  // reading as laggy/stretchy. Flag-and-apply keeps resize + redraw in one frame.
  setupResize() {
    this.resizeObserver = new ResizeObserver(() => {
      this.resizePending = true;
    });
    this.resizeObserver.observe(this.canvas);
    this.handleResize();
    if (this.onRaycast) {
      this.canvas.addEventListener("dblclick", this.handleCanvasDoubleClick);
      this.canvas.addEventListener("touchend", this.handleCanvasTouch);
    }
    this.canvas.addEventListener("mousedown", this.handleGizmoMouseDown, { capture: true });
    window.addEventListener("mousemove", this.handleGizmoMouseMove);
    window.addEventListener("mouseup", this.handleGizmoMouseUp);
  }
  setRenderSize(widthOrNull, height) {
    this.fixedRenderSize = widthOrNull === null ? null : { width: Math.max(1, Math.floor(widthOrNull)), height: Math.max(1, Math.floor(height ?? 1)) };
    this.resizePending = false;
    this.handleResize();
  }
  handleResize() {
    const dpr = window.devicePixelRatio || 1;
    const width = this.fixedRenderSize ? this.fixedRenderSize.width : Math.floor(this.canvas.clientWidth * dpr);
    const height = this.fixedRenderSize ? this.fixedRenderSize.height : Math.floor(this.canvas.clientHeight * dpr);
    if (!this.multisampleTexture || this.canvas.width !== width || this.canvas.height !== height) {
      this.canvas.width = width;
      this.canvas.height = height;
      if (this.compositeUniformBuffer)
        this.writeCompositeViewUniforms();
      this.multisampleTexture = this.device.createTexture({
        label: "multisample HDR render target",
        size: [width, height],
        sampleCount: _Engine.MULTISAMPLE_COUNT,
        format: this.hdrFormat,
        usage: GPUTextureUsage.RENDER_ATTACHMENT
      });
      this.hdrResolveTexture = this.device.createTexture({
        label: "HDR resolve target",
        size: [width, height],
        format: this.hdrFormat,
        usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
      });
      this.multisampleMaskTexture = this.device.createTexture({
        label: "multisample bloom mask",
        size: [width, height],
        sampleCount: _Engine.MULTISAMPLE_COUNT,
        format: _Engine.BLOOM_MASK_FORMAT,
        usage: GPUTextureUsage.RENDER_ATTACHMENT
      });
      this.maskResolveTexture = this.device.createTexture({
        label: "bloom mask resolve",
        size: [width, height],
        format: _Engine.BLOOM_MASK_FORMAT,
        usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
      });
      this.maskResolveView = this.maskResolveTexture.createView();
      const bw = Math.max(1, Math.floor(width / 2));
      const bh = Math.max(1, Math.floor(height / 2));
      const shortSide = Math.max(1, Math.min(bw, bh));
      this.bloomMipCount = Math.max(1, Math.min(_Engine.BLOOM_MAX_LEVELS, Math.floor(Math.log2(shortSide)) - 1));
      this.bloomDownTexture = this.device.createTexture({
        label: "bloom down pyramid",
        size: [bw, bh],
        mipLevelCount: this.bloomMipCount,
        format: this.hdrFormat,
        usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
      });
      this.bloomUpTexture = this.device.createTexture({
        label: "bloom up pyramid",
        size: [bw, bh],
        mipLevelCount: Math.max(1, this.bloomMipCount - 1),
        format: this.hdrFormat,
        usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
      });
      this.bloomDownMipViews = [];
      for (let i = 0; i < this.bloomMipCount; i++) {
        this.bloomDownMipViews.push(this.bloomDownTexture.createView({ baseMipLevel: i, mipLevelCount: 1 }));
      }
      this.bloomUpMipViews = [];
      const upLevels = Math.max(1, this.bloomMipCount - 1);
      for (let i = 0; i < upLevels; i++) {
        this.bloomUpMipViews.push(this.bloomUpTexture.createView({ baseMipLevel: i, mipLevelCount: 1 }));
      }
      this.depthTexture = this.device.createTexture({
        label: "depth texture",
        size: [width, height],
        sampleCount: _Engine.MULTISAMPLE_COUNT,
        format: "depth24plus-stencil8",
        usage: GPUTextureUsage.RENDER_ATTACHMENT
      });
      const depthTextureView = this.depthTexture.createView();
      const colorAttachment = {
        view: this.multisampleTexture.createView(),
        resolveTarget: this.hdrResolveTexture.createView(),
        clearValue: { r: 0, g: 0, b: 0, a: 0 },
        loadOp: "clear",
        storeOp: "discard"
      };
      const maskAttachment = {
        view: this.multisampleMaskTexture.createView(),
        resolveTarget: this.maskResolveView,
        clearValue: { r: 0, g: 0, b: 0, a: 0 },
        loadOp: "clear",
        storeOp: "discard"
      };
      this.renderPassDescriptor = {
        label: "renderPass",
        colorAttachments: [colorAttachment, maskAttachment],
        depthStencilAttachment: {
          view: depthTextureView,
          depthClearValue: 1,
          depthLoadOp: "clear",
          // Main-pass depth is not sampled later (shadow uses its own map, composite is depthless).
          depthStoreOp: "discard",
          stencilClearValue: 0,
          stencilLoadOp: "clear",
          stencilStoreOp: "discard"
        }
      };
      this.compositePassDescriptor = {
        label: "composite pass",
        colorAttachments: [
          {
            view: void 0,
            clearValue: { r: 0, g: 0, b: 0, a: 0 },
            loadOp: "clear",
            storeOp: "store"
          }
        ]
      };
      this.selectionMaskTexture = this.device.createTexture({
        label: "selection mask",
        size: [width, height],
        format: "r8unorm",
        usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.TEXTURE_BINDING
      });
      this.selectionMaskView = this.selectionMaskTexture.createView();
      this.selectionMaskPassDescriptor = {
        label: "selection mask pass",
        colorAttachments: [
          {
            view: this.selectionMaskView,
            clearValue: { r: 0, g: 0, b: 0, a: 0 },
            loadOp: "clear",
            storeOp: "store"
          }
        ]
      };
      this.selectionEdgeBindGroup = this.device.createBindGroup({
        label: "selection edge bind group",
        layout: this.selectionEdgeBindGroupLayout,
        entries: [
          { binding: 0, resource: this.selectionMaskView },
          { binding: 1, resource: this.selectionSampler },
          { binding: 2, resource: { buffer: this.selectionEdgeUniformBuffer } }
        ]
      });
      this.selectionEdgePassDescriptor = {
        label: "selection edge pass",
        colorAttachments: [
          {
            view: void 0,
            loadOp: "load",
            storeOp: "store"
          }
        ]
      };
      this.writeBloomUniforms();
      if (this.compositeBindGroupLayout && this.bloomBlitBindGroupLayout) {
        this.bloomBlitBindGroup = this.device.createBindGroup({
          label: "bloom blit bind group",
          layout: this.bloomBlitBindGroupLayout,
          entries: [
            { binding: 0, resource: this.hdrResolveTexture.createView() },
            { binding: 1, resource: { buffer: this.bloomBlitUniformBuffer } },
            { binding: 2, resource: this.maskResolveView }
          ]
        });
        this.bloomDownsampleBindGroups = [];
        for (let i = 1; i < this.bloomMipCount; i++) {
          this.bloomDownsampleBindGroups.push(this.device.createBindGroup({
            label: `bloom downsample ${i}`,
            layout: this.bloomDownsampleBindGroupLayout,
            entries: [
              { binding: 0, resource: this.bloomDownMipViews[i - 1] },
              { binding: 1, resource: this.bloomSampler }
            ]
          }));
        }
        this.bloomUpsampleBindGroups = [];
        const topIdx = this.bloomMipCount - 2;
        for (let i = topIdx; i >= 0; i--) {
          const srcView = i === topIdx ? this.bloomDownMipViews[this.bloomMipCount - 1] : this.bloomUpMipViews[i + 1];
          this.bloomUpsampleBindGroups.push(this.device.createBindGroup({
            label: `bloom upsample ${i}`,
            layout: this.bloomUpsampleBindGroupLayout,
            entries: [
              { binding: 0, resource: srcView },
              { binding: 1, resource: this.bloomDownMipViews[i] },
              { binding: 2, resource: this.bloomSampler },
              { binding: 3, resource: { buffer: this.bloomUpsampleUniformBuffer } }
            ]
          }));
        }
        this.compositeBloomView = this.bloomMipCount > 1 ? this.bloomUpMipViews[0] : this.bloomDownMipViews[0];
        this.rebuildCompositeBindGroup();
      }
      this.writeCompositeViewUniforms();
      this.camera.aspect = width / height;
      if (this.onRaycast) {
        this.pickTexture = this.device.createTexture({
          label: "pick render target",
          size: [width, height],
          format: "rgba8unorm",
          usage: GPUTextureUsage.RENDER_ATTACHMENT | GPUTextureUsage.COPY_SRC
        });
        this.pickDepthTexture = this.device.createTexture({
          label: "pick depth",
          size: [width, height],
          format: "depth24plus",
          usage: GPUTextureUsage.RENDER_ATTACHMENT
        });
      }
    }
  }
  // Builds the gizmo pipeline, its shared transform bind group, 3 per-color bind
  // groups (R/G/B), and the packed triangle-list vertex buffer. Each original
  // line segment is expanded to 6 verts (2 triangles) carrying (pos, dir, side)
  // so the VS can extrude to a uniform pixel-width ribbon.
  setupGizmo() {
    const SEG = _Engine.GIZMO_RING_SEGMENTS;
    const R = _Engine.GIZMO_RING_RADIUS;
    const ringVerts = SEG * 6;
    this.gizmoDraws = [
      { first: 0, count: 6, color: 0 },
      // X axis
      { first: 6, count: 6, color: 1 },
      // Y axis
      { first: 12, count: 6, color: 2 },
      // Z axis
      { first: 18, count: ringVerts, color: 0 },
      // X ring (YZ plane)
      { first: 18 + ringVerts, count: ringVerts, color: 1 },
      // Y ring (XZ plane)
      { first: 18 + 2 * ringVerts, count: ringVerts, color: 2 }
      // Z ring (XY plane)
    ];
    const verts = [];
    const pushSeg = (p0, p1, t0, t1) => {
      const d = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
      const dn = [-d[0], -d[1], -d[2]];
      verts.push(p0[0], p0[1], p0[2], d[0], d[1], d[2], -1, t0);
      verts.push(p0[0], p0[1], p0[2], d[0], d[1], d[2], 1, t0);
      verts.push(p1[0], p1[1], p1[2], dn[0], dn[1], dn[2], -1, t1);
      verts.push(p0[0], p0[1], p0[2], d[0], d[1], d[2], 1, t0);
      verts.push(p1[0], p1[1], p1[2], dn[0], dn[1], dn[2], 1, t1);
      verts.push(p1[0], p1[1], p1[2], dn[0], dn[1], dn[2], -1, t1);
    };
    const L = _Engine.GIZMO_AXIS_LENGTH;
    pushSeg([0, 0, 0], [L, 0, 0], 0, 1);
    pushSeg([0, 0, 0], [0, L, 0], 0, 1);
    pushSeg([0, 0, 0], [0, 0, L], 0, 1);
    for (let plane = 0; plane < 3; plane++) {
      for (let i = 0; i < SEG; i++) {
        const t0 = i / SEG * Math.PI * 2;
        const t1 = (i + 1) / SEG * Math.PI * 2;
        const c0 = Math.cos(t0) * R, s0 = Math.sin(t0) * R;
        const c1 = Math.cos(t1) * R, s1 = Math.sin(t1) * R;
        if (plane === 0)
          pushSeg([0, c0, s0], [0, c1, s1], -1, -1);
        else if (plane === 1)
          pushSeg([s0, 0, c0], [s1, 0, c1], -1, -1);
        else
          pushSeg([c0, s0, 0], [c1, s1, 0], -1, -1);
      }
    }
    const geom = new Float32Array(verts);
    this.gizmoVertexBuffer = this.device.createBuffer({
      label: "gizmo vertex buffer",
      size: geom.byteLength,
      usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(this.gizmoVertexBuffer, 0, geom);
    this.gizmoTransformBuffer = this.device.createBuffer({
      label: "gizmo transform",
      size: 80,
      // mat4 (64) + vec2 viewport (8) + thickness f32 (4) + pad (4)
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    const bg0Layout = this.device.createBindGroupLayout({
      label: "gizmo group 0 layout (camera + transform)",
      entries: [
        { binding: 0, visibility: GPUShaderStage.VERTEX, buffer: { type: "uniform" } },
        { binding: 1, visibility: GPUShaderStage.VERTEX, buffer: { type: "uniform" } }
      ]
    });
    const bg1Layout = this.device.createBindGroupLayout({
      label: "gizmo group 1 layout (color)",
      entries: [{ binding: 0, visibility: GPUShaderStage.FRAGMENT, buffer: { type: "uniform" } }]
    });
    const pipelineLayout = this.device.createPipelineLayout({
      label: "gizmo pipeline layout",
      bindGroupLayouts: [bg0Layout, bg1Layout]
    });
    const shader = this.device.createShaderModule({ label: "gizmo shader", code: GIZMO_SHADER_WGSL });
    this.gizmoPipeline = this.device.createRenderPipeline({
      label: "gizmo pipeline",
      layout: pipelineLayout,
      vertex: {
        module: shader,
        entryPoint: "vs",
        buffers: [
          {
            arrayStride: 8 * 4,
            // pos(3) + segDir(3) + side(1) + axisT(1) = 8 floats
            attributes: [
              { shaderLocation: 0, offset: 0, format: "float32x3" },
              // position
              { shaderLocation: 1, offset: 3 * 4, format: "float32x3" },
              // segDir
              { shaderLocation: 2, offset: 6 * 4, format: "float32" },
              // side
              { shaderLocation: 3, offset: 7 * 4, format: "float32" }
              // axisT
            ]
          }
        ]
      },
      fragment: {
        module: shader,
        entryPoint: "fs",
        targets: [
          {
            format: this.presentationFormat,
            blend: {
              color: { srcFactor: "src-alpha", dstFactor: "one-minus-src-alpha", operation: "add" },
              alpha: { srcFactor: "one", dstFactor: "one-minus-src-alpha", operation: "add" }
            }
          }
        ]
      },
      primitive: { topology: "triangle-list", cullMode: "none" },
      multisample: { count: 1 }
    });
    this.gizmoBindGroup0 = this.device.createBindGroup({
      label: "gizmo bind group 0",
      layout: bg0Layout,
      entries: [
        { binding: 0, resource: { buffer: this.cameraUniformBuffer } },
        { binding: 1, resource: { buffer: this.gizmoTransformBuffer } }
      ]
    });
    const colors = [
      new Float32Array([1, 0.24, 0.38, 1]),
      // X: warm red, slight pink
      new Float32Array([0.35, 0.95, 0.52, 1]),
      // Y: emerald
      new Float32Array([0.33, 0.62, 1, 1])
      // Z: azure
    ];
    this.gizmoColorBindGroups = [];
    for (let i = 0; i < 3; i++) {
      const buf = this.device.createBuffer({
        label: `gizmo color ${i}`,
        size: 16,
        usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
      });
      this.device.queue.writeBuffer(buf, 0, colors[i]);
      this.gizmoColorBindGroups.push(this.device.createBindGroup({
        label: `gizmo color bg ${i}`,
        layout: bg1Layout,
        entries: [{ binding: 0, resource: { buffer: buf } }]
      }));
    }
    this.gizmoPassDescriptor = {
      label: "gizmo pass",
      colorAttachments: [
        {
          view: void 0,
          loadOp: "load",
          storeOp: "store"
        }
      ]
    };
  }
  // Step 4: Create camera and uniform buffer
  setupCamera() {
    this.cameraUniformBuffer = this.device.createBuffer({
      label: "camera uniforms",
      size: 40 * 4,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.camera = new Camera(Math.PI, Math.PI / 2.5, this.cameraConfig.distance, this.cameraConfig.target, this.cameraConfig.fov);
    this.camera.aspect = this.canvas.width / this.canvas.height;
    this.camera.attachControl(this.canvas);
  }
  setCameraTarget(modelOrVec, boneName, offset) {
    if (modelOrVec === null) {
      this.cameraTargetModel = null;
      return;
    }
    if ("x" in modelOrVec && "y" in modelOrVec && "z" in modelOrVec) {
      this.cameraTargetModel = null;
      this.camera.target.x = modelOrVec.x;
      this.camera.target.y = modelOrVec.y;
      this.camera.target.z = modelOrVec.z;
      return;
    }
    this.cameraTargetModel = modelOrVec;
    this.cameraTargetBoneName = boneName ?? "";
    this.cameraTargetOffset.x = offset?.x ?? 0;
    this.cameraTargetOffset.y = offset?.y ?? 0;
    this.cameraTargetOffset.z = offset?.z ?? 0;
  }
  /** Souls-style follow cam: orbit center tracks a model bone each frame. Shorthand for setCameraTarget(model, boneName, offset). */
  setCameraFollow(model, boneName, offset, smoothing) {
    if (model === null) {
      this.cameraTargetModel = null;
      return;
    }
    this.cameraTargetModel = model;
    this.cameraTargetBoneName = boneName ?? "\u5168\u3066\u306E\u89AA";
    this.cameraTargetOffset.x = offset?.x ?? 0;
    this.cameraTargetOffset.y = offset?.y ?? 0;
    this.cameraTargetOffset.z = offset?.z ?? 0;
    this.cameraFollowSmoothing = Math.max(0, smoothing ?? 0);
    this.cameraFollowSeeded = false;
  }
  // ── VMD camera track ──
  // A dedicated camera VMD (target / rotation / distance / fov animated). Motion VMDs loaded
  // via model.loadVmd never touch the camera — the camera shot is opt-in through here.
  /** Load a camera VMD (dedicated camera file, or any VMD's camera block) and drive the shot
   *  from it. Default-on once a non-empty track loads; toggle with setCameraVmdEnabled. */
  async loadCameraVmd(url) {
    const frames = await VMDLoader.loadCamera(url);
    this.cameraAnimation = frames.length ? new CameraAnimation(frames) : null;
    this.camera.setVmdDriven(this.cameraAnimation !== null);
  }
  /** Load a camera VMD from an already-fetched buffer (e.g. a File the user dropped). */
  loadCameraVmdFromBuffer(buffer) {
    const frames = VMDLoader.loadCameraFromBuffer(buffer);
    this.cameraAnimation = frames.length ? new CameraAnimation(frames) : null;
    this.camera.setVmdDriven(this.cameraAnimation !== null);
  }
  /** Turn the loaded camera VMD on/off (falls back to orbit when off). No-op if none loaded. */
  setCameraVmdEnabled(enabled) {
    this.camera.setVmdDriven(enabled && this.cameraAnimation !== null);
    if (!enabled && this.cameraTargetModel) {
      this.cameraFollowSeeded = false;
    }
  }
  /** True while the orbit target is riding a model bone (setCameraFollow). */
  isCameraFollowing() {
    return this.cameraTargetModel !== null;
  }
  /** True while the loaded camera VMD is actively driving the shot. */
  isCameraVmdEnabled() {
    return this.camera.vmdDriven;
  }
  /** True if a (non-empty) camera VMD is loaded, regardless of enabled state. */
  hasCameraVmd() {
    return this.cameraAnimation !== null;
  }
  /** Drop the loaded camera VMD and return to orbit control. */
  clearCameraVmd() {
    this.cameraAnimation = null;
    this.camera.setVmdDriven(false);
  }
  // Clock the camera VMD runs on: the first model with an active clip (playing or scrubbed),
  // so a static stage in the scene never freezes the shot at frame 0. Falls back to the first
  // model, then to 0 (empty scene).
  cameraClockTime() {
    let first = null;
    for (const inst of this.modelInstances.values()) {
      const p = inst.model.getAnimationProgress();
      if (first === null)
        first = p.current;
      if (p.playing || p.paused)
        return p.current;
    }
    return first ?? 0;
  }
  /** Current orbit eye position (spherical coords resolved to a point). */
  getCameraPosition() {
    return this.camera.getPosition();
  }
  getCameraDistance() {
    return this.camera.radius;
  }
  setCameraDistance(d) {
    this.camera.radius = d;
  }
  getCameraAlpha() {
    return this.camera.alpha;
  }
  setCameraAlpha(a) {
    this.camera.alpha = a;
  }
  getCameraBeta() {
    return this.camera.beta;
  }
  setCameraBeta(b) {
    this.camera.beta = b;
  }
  // Step 5: Create lighting buffers
  setupLighting() {
    this.lightUniformBuffer = this.device.createBuffer({
      label: "light uniforms",
      size: 64 * 4,
      // ambientColor vec4f (4) + 4 lights * 2 vec4f each (32) = 36 f32 padded to 64
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.lightData.fill(0);
    this.lightCount = 0;
    this.writeWorld();
    this.writeSun(0);
  }
  /**
   * Write world ambient. For a uniform-radiance world, hemispherical irradiance
   * is E = π·L and a Lambertian BRDF reflects (albedo/π)·E = albedo·L, so the
   * shader's ambient uniform is just `world.color × world.strength` — no /π.
   */
  writeWorld() {
    const s = this.world.strength;
    this.lightData[0] = this.world.color.x * s;
    this.lightData[1] = this.world.color.y * s;
    this.lightData[2] = this.world.color.z * s;
    this.lightData[3] = 0;
    this.updateLightBuffer();
  }
  /** Write sun lamp into light slot `index` (0..3). Layout mirrors the WGSL struct. */
  writeSun(index) {
    if (index < 0 || index >= 4)
      return;
    const normalized = this.sun.direction.normalize();
    const base = 4 + index * 8;
    this.lightData[base] = normalized.x;
    this.lightData[base + 1] = normalized.y;
    this.lightData[base + 2] = normalized.z;
    this.lightData[base + 3] = 0;
    this.lightData[base + 4] = this.sun.color.x;
    this.lightData[base + 5] = this.sun.color.y;
    this.lightData[base + 6] = this.sun.color.z;
    this.lightData[base + 7] = this.sun.strength;
    if (index >= this.lightCount)
      this.lightCount = index + 1;
    this.updateLightBuffer();
  }
  /** Update the world environment (Blender: World Background). Ambient recomputes immediately. */
  setWorld(options) {
    if (options.color)
      this.world.color = options.color;
    if (options.strength !== void 0)
      this.world.strength = options.strength;
    this.writeWorld();
  }
  /** Update the sun lamp (Blender: Light > Sun). Direction change marks shadow VP dirty. */
  setSun(options) {
    if (options.color)
      this.sun.color = options.color;
    if (options.strength !== void 0)
      this.sun.strength = options.strength;
    if (options.direction) {
      this.sun.direction = options.direction;
      this.shadowLightVPDirty = true;
    }
    this.writeSun(0);
  }
  getWorld() {
    return this.world;
  }
  getSun() {
    return this.sun;
  }
  addGround(options) {
    const opts = {
      width: 160,
      height: 160,
      diffuseColor: new Vec3(0.9, 0.1, 1),
      fadeStart: 10,
      fadeEnd: 80,
      shadowStrength: 1,
      gridSpacing: 4.2,
      gridLineWidth: 0.012,
      gridLineOpacity: 0.4,
      gridLineColor: new Vec3(0.85, 0.85, 0.85),
      noiseStrength: 0.05,
      opacity: 1,
      ...options
    };
    this.createGroundGeometry(opts.width, opts.height);
    this.createShadowGroundResources(opts);
    this.hasGround = true;
    this.groundDrawCall = {
      type: "ground",
      count: 6,
      firstIndex: 0,
      bindGroup: this.groundShadowBindGroup,
      materialName: "Ground",
      groupId: null
    };
  }
  updateLightBuffer() {
    this.device.queue.writeBuffer(this.lightUniformBuffer, 0, this.lightData);
  }
  getStats() {
    return { ...this.stats };
  }
  // The render loop runs at display rate, always. A frame-rate cap used to be
  // offered here for high-refresh displays, on the reasoning that VMD content
  // is 30fps and running the whole pipeline at 240 buys nothing. Nothing ever
  // called it — every product in the family chases native refresh, because
  // dropping frames a display can show is the one thing that reads as cheap.
  // Physics already decouples: it steps at a fixed 60Hz behind an accumulator
  // and the drawn pose is interpolated between substeps, so a 240Hz display
  // costs four interpolations per simulation step, not four simulations.
  runRenderLoop(callback) {
    this.renderLoopCallback = callback || null;
    const loop = () => {
      this.animationFrameId = requestAnimationFrame(loop);
      this.render();
      if (this.renderLoopCallback) {
        this.renderLoopCallback();
      }
    };
    this.animationFrameId = requestAnimationFrame(loop);
  }
  stopRenderLoop() {
    if (this.animationFrameId !== null) {
      cancelAnimationFrame(this.animationFrameId);
      this.animationFrameId = null;
    }
    this.renderLoopCallback = null;
  }
  dispose() {
    this.stopRenderLoop();
    this.forEachInstance((inst) => inst.model.stop());
    if (_Engine.instance === this)
      _Engine.instance = null;
    if (this.camera)
      this.camera.detachControl();
    if (this.onRaycast) {
      this.canvas.removeEventListener("dblclick", this.handleCanvasDoubleClick);
      this.canvas.removeEventListener("touchend", this.handleCanvasTouch);
    }
    this.canvas.removeEventListener("mousedown", this.handleGizmoMouseDown, { capture: true });
    window.removeEventListener("mousemove", this.handleGizmoMouseMove);
    window.removeEventListener("mouseup", this.handleGizmoMouseUp);
    if (this.resizeObserver) {
      this.resizeObserver.disconnect();
      this.resizeObserver = null;
    }
    this.forEachInstance((inst) => {
      for (const install of inst.styleGroups.values())
        install.uniformBuffer.destroy();
      inst.styleGroups.clear();
    });
    this.zeroStyleBuffer?.destroy();
  }
  async loadModel(nameOrPath, pathOrOptions) {
    if (pathOrOptions !== void 0 && typeof pathOrOptions === "object" && "files" in pathOrOptions) {
      const name2 = nameOrPath;
      const pmxFile = pathOrOptions.pmxFile ?? findFirstPmxFileInList(pathOrOptions.files);
      if (!pmxFile)
        throw new Error("No .pmx file found in the selected folder");
      const map = fileListToMap(pathOrOptions.files);
      const pmxKey = normalizeAssetPath(pmxFile.webkitRelativePath || pmxFile.name);
      const reader = createFileMapAssetReader(map);
      const model2 = await PmxLoader.loadFromReader(reader, pmxKey);
      model2.setName(name2);
      await this.addModel(model2, pmxKey, name2, reader);
      return model2;
    }
    const pmxPath = pathOrOptions === void 0 ? nameOrPath : pathOrOptions;
    const name = pathOrOptions === void 0 ? "model_" + this._nextDefaultModelId++ : nameOrPath;
    const model = await PmxLoader.load(pmxPath);
    model.setName(name);
    await this.addModel(model, pmxPath, name);
    return model;
  }
  async addModel(model, pmxPath, name, assetReader) {
    const requested = name ?? model.name;
    let key = requested;
    let n = 1;
    while (this.modelInstances.has(key)) {
      key = `${requested}_${n++}`;
    }
    const reader = assetReader ?? createFetchAssetReader();
    const basePath = deriveBasePathFromPmxPath(pmxPath);
    model.setAssetContext(reader, basePath);
    await this.setupModelInstance(key, model, basePath, reader);
    return key;
  }
  removeModel(name) {
    const inst = this.modelInstances.get(name);
    if (!inst)
      return;
    inst.model.stop();
    for (const path of inst.textureCacheKeys) {
      const tex = this.textureCache.get(path);
      if (!tex)
        continue;
      let shared = false;
      for (const other of this.modelInstances.values()) {
        if (other !== inst && other.textureCacheKeys.includes(path)) {
          shared = true;
          break;
        }
      }
      if (!shared) {
        tex.destroy();
        this.textureCache.delete(path);
        this.textureAlphaCache.delete(path);
      }
    }
    for (const buf of inst.gpuBuffers) {
      buf.destroy();
    }
    for (const install of inst.styleGroups.values())
      install.uniformBuffer.destroy();
    this.modelInstances.delete(name);
  }
  getModelNames() {
    return Array.from(this.modelInstances.keys());
  }
  getModel(name) {
    return this.modelInstances.get(name)?.model ?? null;
  }
  /**
   * Place a model in the scene — position, rotation, uniform scale, visibility. The
   * transform is a root offset baked into skinning (moves the whole rig), so it composes
   * with animation. Use it to sit a `stage.pmx` with a character, or to fit/hide either.
   * Scale is **uniform** (normals renormalize in-shader). Don't scale a physics-driven
   * character — its colliders won't scale; scale stages (which are typically physics-free).
   */
  setModelTransform(name, transform) {
    const model = this.modelInstances.get(name)?.model;
    if (!model)
      return;
    if (transform.position)
      model.setPosition(transform.position);
    if (transform.rotation)
      model.setRotation(transform.rotation);
    if (transform.scale !== void 0)
      model.setScale(transform.scale);
    if (transform.visible !== void 0)
      model.setVisible(transform.visible);
  }
  /** Read a model's scene transform (for serialization into a scene descriptor). */
  getModelTransform(name) {
    const model = this.modelInstances.get(name)?.model;
    if (!model)
      return null;
    const p = model.position;
    return {
      position: new Vec3(p.x, p.y, p.z),
      rotation: model.rotation.clone(),
      scale: model.scale,
      visible: model.visible
    };
  }
  markVertexBufferDirty(modelNameOrModel) {
    if (modelNameOrModel === void 0)
      return;
    if (typeof modelNameOrModel === "string") {
      const inst = this.modelInstances.get(modelNameOrModel);
      if (inst)
        inst.vertexBufferNeedsUpdate = true;
      return;
    }
    for (const inst of this.modelInstances.values()) {
      if (inst.model === modelNameOrModel) {
        inst.vertexBufferNeedsUpdate = true;
        return;
      }
    }
  }
  setSelectedMaterial(modelName, materialName) {
    this.selectedMaterial = modelName && materialName ? { modelName, materialName } : null;
  }
  setSelectedBone(modelName, boneName) {
    if (!modelName || !boneName) {
      this.selectedBone = null;
      return;
    }
    const inst = this.modelInstances.get(modelName);
    if (!inst) {
      this.selectedBone = null;
      return;
    }
    const boneIndex = inst.model.getSkeleton().bones.findIndex((b) => b.name === boneName);
    this.selectedBone = boneIndex >= 0 ? { modelName, boneName, boneIndex } : null;
  }
  // Build a material's bind group with binding(4) pointing at a given StyleUniforms buffer
  // (the group's buffer when grouped, or the shared zero buffer when ungrouped).
  createMaterialBindGroup(label, baseEntries, styleBuffer) {
    return this.device.createBindGroup({
      label,
      layout: this.mainPerMaterialBindGroupLayout,
      entries: [...baseEntries, { binding: 4, resource: { buffer: styleBuffer } }]
    });
  }
  setMaterialVisible(modelName, materialName, visible) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return;
    if (visible)
      inst.hiddenMaterials.delete(materialName);
    else
      inst.hiddenMaterials.add(materialName);
  }
  toggleMaterialVisible(modelName, materialName) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return;
    if (inst.hiddenMaterials.has(materialName))
      inst.hiddenMaterials.delete(materialName);
    else
      inst.hiddenMaterials.add(materialName);
  }
  isMaterialVisible(modelName, materialName) {
    const inst = this.modelInstances.get(modelName);
    return inst ? !inst.hiddenMaterials.has(materialName) : false;
  }
  // Toggle the GPU vertex-morph path. Only affects models loaded afterwards.
  setGpuMorphsEnabled(enabled) {
    this.useGpuMorphs = enabled;
  }
  /**
   * Engine-wide IK switch. Off suppresses every chain regardless of what any
   * motion says — for hosts that pose the skeleton themselves and want their
   * own rotations left alone. On (the default) hands the decision to the clip,
   * which carries per-chain state from the VMD it came from.
   */
  setIKEnabled(enabled) {
    this.ikEnabled = enabled;
  }
  getIKEnabled() {
    return this.ikEnabled;
  }
  setPhysicsEnabled(enabled) {
    this.physicsEnabled = enabled;
  }
  getPhysicsEnabled() {
    return this.physicsEnabled;
  }
  /**
   * Scene gravity, applied to every model's cloth and hair. The default is
   * (0, -98, 0) — MMD's own scale, where a character stands about 20 units
   * tall. Lower magnitudes float; tilting it sideways hangs everything on a
   * slant, which is the cheap way to fake a strong draught.
   */
  setGravity(gravity) {
    this.gravity = new Vec3(gravity.x, gravity.y, gravity.z);
    this.forEachInstance((inst) => inst.physics?.setGravity(this.gravity));
  }
  getGravity() {
    return new Vec3(this.gravity.x, this.gravity.y, this.gravity.z);
  }
  /**
   * Air movement across the scene — null is still air.
   *
   * Applied as an acceleration alongside gravity, so `strength` is in the same
   * units: against the default gravity of 98, a strength of 10-30 reads as a
   * breeze through hair and a skirt without lifting them off the body. Gusting
   * is driven by simulated time rather than wall time, so an exported take
   * gusts exactly as the preview did.
   */
  setWind(wind) {
    this.wind = wind ? { ...wind, direction: new Vec3(wind.direction.x, wind.direction.y, wind.direction.z) } : null;
    this.forEachInstance((inst) => inst.physics?.setWind(this.wind));
  }
  getWind() {
    return this.wind ? { ...this.wind, direction: new Vec3(this.wind.direction.x, this.wind.direction.y, this.wind.direction.z) } : null;
  }
  resetPhysics() {
    this.forEachInstance((inst) => {
      if (!inst.physics)
        return;
      inst.model.update(0, this.ikEnabled);
      inst.physics.reset(inst.model.getWorldMatrices());
      inst.vertexBufferNeedsUpdate = true;
    });
  }
  forEachInstance(fn) {
    for (const inst of this.modelInstances.values())
      fn(inst);
  }
  updateInstances(deltaTime) {
    let animMs = 0;
    let physicsMs = 0;
    this.forEachInstance((inst) => {
      const tAnim = performance.now();
      const verticesChanged = inst.model.update(deltaTime, this.ikEnabled);
      animMs += performance.now() - tAnim;
      if (inst.gpuMorph) {
        if (inst.model.consumeMorphWeightsDirty()) {
          const eff = inst.model.getEffectiveMorphWeights();
          const wd = inst.gpuMorph.weightsData;
          const n = Math.min(wd.length, eff.length);
          for (let i = 0; i < n; i++) {
            const w = eff[i];
            wd[i] = w < 1e-4 ? 0 : w;
          }
          this.device.queue.writeBuffer(inst.gpuMorph.weightsBuffer, 0, wd);
          inst.gpuMorph.dispatchNeeded = true;
        }
      } else if (verticesChanged) {
        inst.vertexBufferNeedsUpdate = true;
      }
      if (inst.physics && this.physicsEnabled) {
        const tPhys = performance.now();
        inst.physics.step(deltaTime, inst.model.getWorldMatrices(), inst.model.getBoneInverseBindMatrices());
        physicsMs += performance.now() - tPhys;
      }
      if (inst.vertexBufferNeedsUpdate)
        this.updateVertexBuffer(inst);
    });
    this.frameAnimMsRaw = animMs;
    this.framePhysicsMsRaw = physicsMs;
    const EMA = 0.1;
    this.cpuAnimMs += (animMs - this.cpuAnimMs) * EMA;
    this.cpuPhysicsMs += (physicsMs - this.cpuPhysicsMs) * EMA;
  }
  updateVertexBuffer(inst) {
    if (inst.gpuMorph) {
      inst.vertexBufferNeedsUpdate = false;
      return;
    }
    const vertices = inst.model.getVertices();
    if (!vertices?.length)
      return;
    const range = inst.model.consumeVertexUploadRange();
    if (range) {
      const STRIDE = 8;
      const firstFloat = range.minVert * STRIDE;
      const floatLen = (range.maxVert - range.minVert + 1) * STRIDE;
      const byteOffset = firstFloat * 4;
      this.device.queue.writeBuffer(inst.vertexBuffer, byteOffset, vertices.buffer, vertices.byteOffset + byteOffset, floatLen * 4);
    } else {
      this.device.queue.writeBuffer(inst.vertexBuffer, 0, vertices);
    }
    inst.vertexBufferNeedsUpdate = false;
  }
  // One compute pass covering every model whose morph weights changed this frame.
  dispatchMorphCompute(encoder) {
    let pass = null;
    for (const inst of this.modelInstances.values()) {
      const gm = inst.gpuMorph;
      if (!gm || !gm.dispatchNeeded)
        continue;
      if (!pass) {
        pass = encoder.beginComputePass({ label: "morph compute" });
        pass.setPipeline(this.morphComputePipeline);
      }
      pass.setBindGroup(0, gm.bindGroup);
      pass.dispatchWorkgroups(gm.workgroups);
      gm.dispatchNeeded = false;
    }
    if (pass)
      pass.end();
  }
  async setupModelInstance(name, model, basePath, assetReader) {
    const vertices = model.getVertices();
    const skinning = model.getSkinning();
    const skeleton = model.getSkeleton();
    const boneCount = skeleton.bones.length;
    const matrixSize = boneCount * 16 * 4;
    const vertexBuffer = this.device.createBuffer({
      label: `${name}: vertex buffer`,
      size: vertices.byteLength,
      // STORAGE so the morph compute pass can write morphed positions in place.
      usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST | GPUBufferUsage.STORAGE
    });
    this.device.queue.writeBuffer(vertexBuffer, 0, vertices);
    const jointsBuffer = this.device.createBuffer({
      label: `${name}: joints buffer`,
      size: skinning.joints.byteLength,
      usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(jointsBuffer, 0, skinning.joints.buffer, skinning.joints.byteOffset, skinning.joints.byteLength);
    const weightsBuffer = this.device.createBuffer({
      label: `${name}: weights buffer`,
      size: skinning.weights.byteLength,
      usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(weightsBuffer, 0, skinning.weights.buffer, skinning.weights.byteOffset, skinning.weights.byteLength);
    const skinMatrixBuffer = this.device.createBuffer({
      label: `${name}: skin matrices`,
      size: Math.max(256, matrixSize),
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST
    });
    const indices = model.getIndices();
    if (!indices)
      throw new Error("Model has no index buffer");
    const indexBuffer = this.device.createBuffer({
      label: `${name}: index buffer`,
      size: indices.byteLength,
      usage: GPUBufferUsage.INDEX | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(indexBuffer, 0, indices);
    const rbs = model.getRigidbodies();
    const physics = rbs.length > 0 ? new RezePhysics(rbs, model.getJoints()) : null;
    if (physics) {
      physics.setGravity(this.gravity);
      if (this.wind)
        physics.setWind(this.wind);
    }
    const shadowBindGroup = this.device.createBindGroup({
      label: `${name}: shadow bind`,
      layout: this.shadowDepthPipeline.getBindGroupLayout(0),
      entries: [
        { binding: 0, resource: { buffer: this.shadowLightVPBuffer } },
        { binding: 1, resource: { buffer: skinMatrixBuffer } },
        { binding: 2, resource: this.materialSampler }
      ]
    });
    const mainPerInstanceBindGroup = this.device.createBindGroup({
      label: `${name}: main per-instance bind group`,
      layout: this.mainPerInstanceBindGroupLayout,
      entries: [{ binding: 0, resource: { buffer: skinMatrixBuffer } }]
    });
    const pickPerInstanceBindGroup = this.device.createBindGroup({
      label: `${name}: pick per-instance bind group`,
      layout: this.pickPerInstanceBindGroupLayout,
      entries: [{ binding: 0, resource: { buffer: skinMatrixBuffer } }]
    });
    const gpuBuffers = [vertexBuffer, indexBuffer, jointsBuffer, weightsBuffer, skinMatrixBuffer];
    const gpuMorph = this.createGpuMorph(name, model, vertexBuffer, gpuBuffers);
    const inst = {
      name,
      model,
      basePath,
      assetReader,
      gpuBuffers,
      textureCacheKeys: [],
      vertexBuffer,
      indexBuffer,
      jointsBuffer,
      weightsBuffer,
      skinMatrixBuffer,
      drawCalls: [],
      shadowDrawCalls: [],
      shadowBindGroup,
      mainPerInstanceBindGroup,
      pickPerInstanceBindGroup,
      pickDrawCalls: [],
      hiddenMaterials: /* @__PURE__ */ new Set(),
      physics,
      vertexBufferNeedsUpdate: false,
      gpuMorph,
      styleGroups: /* @__PURE__ */ new Map(),
      materialToGroup: /* @__PURE__ */ new Map(),
      styleGroupGen: /* @__PURE__ */ new Map()
    };
    await this.setupMaterialsForInstance(inst);
    this.modelInstances.set(name, inst);
  }
  // Build the per-model GPU vertex-morph state. Returns null (and leaves the model on the
  // CPU morph path) when the model has no vertex morphs. Created buffers are pushed into
  // gpuBuffers so they're released with the instance.
  createGpuMorph(name, model, vertexBuffer, gpuBuffers) {
    if (!this.useGpuMorphs)
      return null;
    const data = model.buildMorphComputeData();
    if (!data)
      return null;
    const RO = GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST;
    const mkStorage = (label, arr) => {
      const buf = this.device.createBuffer({
        label: `${name}: morph ${label}`,
        size: Math.max(arr.byteLength, 4),
        usage: RO
      });
      this.device.queue.writeBuffer(buf, 0, arr);
      gpuBuffers.push(buf);
      return buf;
    };
    const baseBuf = mkStorage("basePositions", data.basePositions);
    const rowBuf = mkStorage("rowStart", data.rowStart);
    const colMorphBuf = mkStorage("colMorph", data.colMorph);
    const colOffsetBuf = mkStorage("colOffset", data.colOffset);
    const weightsBuffer = this.device.createBuffer({
      label: `${name}: morph weights`,
      size: Math.max(data.morphCount * 4, 4),
      usage: RO
    });
    gpuBuffers.push(weightsBuffer);
    const paramsBuffer = this.device.createBuffer({
      label: `${name}: morph params`,
      size: 16,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(paramsBuffer, 0, new Uint32Array([data.vertexCount, 0, 0, 0]));
    gpuBuffers.push(paramsBuffer);
    const bindGroup = this.device.createBindGroup({
      label: `${name}: morph compute bind group`,
      layout: this.morphComputeBindGroupLayout,
      entries: [
        { binding: 0, resource: { buffer: baseBuf } },
        { binding: 1, resource: { buffer: rowBuf } },
        { binding: 2, resource: { buffer: colMorphBuf } },
        { binding: 3, resource: { buffer: colOffsetBuf } },
        { binding: 4, resource: { buffer: weightsBuffer } },
        { binding: 5, resource: { buffer: vertexBuffer } },
        { binding: 6, resource: { buffer: paramsBuffer } }
      ]
    });
    model.enableGpuMorphs();
    return {
      bindGroup,
      weightsBuffer,
      weightsData: new Float32Array(data.morphCount),
      workgroups: Math.ceil(data.vertexCount / 64),
      dispatchNeeded: false
      // vertex buffer already holds base; dispatch on first weight change
    };
  }
  createGroundGeometry(width = 100, height = 100) {
    const halfWidth = width / 2;
    const halfHeight = height / 2;
    const vertices = new Float32Array([
      // Bottom-left
      -halfWidth,
      0,
      -halfHeight,
      // position
      0,
      1,
      0,
      // normal (up)
      0,
      0,
      // uv
      // Bottom-right
      halfWidth,
      0,
      -halfHeight,
      // position
      0,
      1,
      0,
      // normal (up)
      1,
      0,
      // uv
      // Top-right
      halfWidth,
      0,
      halfHeight,
      // position
      0,
      1,
      0,
      // normal (up)
      1,
      1,
      // uv
      // Top-left
      -halfWidth,
      0,
      halfHeight,
      // position
      0,
      1,
      0,
      // normal (up)
      0,
      1
      // uv
    ]);
    const indices = new Uint16Array([
      0,
      1,
      2,
      // First triangle
      0,
      2,
      3
      // Second triangle
    ]);
    this.groundVertexBuffer = this.device.createBuffer({
      label: "ground vertex buffer",
      size: vertices.byteLength,
      usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(this.groundVertexBuffer, 0, vertices);
    this.groundIndexBuffer = this.device.createBuffer({
      label: "ground index buffer",
      size: indices.byteLength,
      usage: GPUBufferUsage.INDEX | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(this.groundIndexBuffer, 0, indices);
  }
  createShadowGroundResources(opts) {
    const { diffuseColor, fadeStart, fadeEnd, shadowStrength, gridSpacing, gridLineWidth, gridLineOpacity, gridLineColor, noiseStrength, opacity } = opts;
    const gb = new Float32Array(16);
    gb[0] = diffuseColor.x;
    gb[1] = diffuseColor.y;
    gb[2] = diffuseColor.z;
    gb[3] = fadeStart;
    gb[4] = fadeEnd;
    gb[5] = shadowStrength;
    gb[6] = 1 / _Engine.SHADOW_MAP_SIZE;
    gb[7] = gridSpacing;
    gb[8] = gridLineWidth;
    gb[9] = gridLineOpacity;
    gb[10] = noiseStrength;
    gb[11] = opacity;
    gb[12] = gridLineColor.x;
    gb[13] = gridLineColor.y;
    gb[14] = gridLineColor.z;
    gb[15] = 0;
    this.groundShadowMaterialBuffer = this.device.createBuffer({
      size: gb.byteLength,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(this.groundShadowMaterialBuffer, 0, gb);
    this.groundShadowBindGroup = this.device.createBindGroup({
      label: "ground shadow bind",
      layout: this.groundShadowBindGroupLayout,
      entries: [
        { binding: 0, resource: { buffer: this.cameraUniformBuffer } },
        { binding: 1, resource: { buffer: this.lightUniformBuffer } },
        { binding: 2, resource: this.shadowMapDepthView },
        { binding: 3, resource: this.shadowComparisonSampler },
        { binding: 4, resource: { buffer: this.groundShadowMaterialBuffer } },
        { binding: 5, resource: { buffer: this.shadowLightVPBuffer } }
      ]
    });
  }
  updateShadowLightVP() {
    const t = this.camera.target;
    const moved = Math.abs(t.x - this.shadowCenter.x) > 1e-3 || Math.abs(t.y - this.shadowCenter.y) > 1e-3 || Math.abs(t.z - this.shadowCenter.z) > 1e-3;
    if (!this.shadowLightVPDirty && !moved)
      return;
    this.shadowLightVPDirty = false;
    this.shadowCenter.setXYZ(t.x, t.y, t.z);
    const dir = new Vec3(this.sun.direction.x, this.sun.direction.y, this.sun.direction.z);
    dir.normalize();
    const up = Math.abs(dir.y) > 0.99 ? new Vec3(0, 0, -1) : new Vec3(0, 1, 0);
    const right = Vec3.crossInto(up, dir, new Vec3(0, 0, 0)).normalize();
    const upv = Vec3.crossInto(dir, right, new Vec3(0, 0, 0));
    const texel = 64 / _Engine.SHADOW_MAP_SIZE;
    const tr = Math.round(t.dot(right) / texel) * texel;
    const tu = Math.round(t.dot(upv) / texel) * texel;
    const td = t.dot(dir);
    const target = new Vec3(right.x * tr + upv.x * tu + dir.x * td, right.y * tr + upv.y * tu + dir.y * td, right.z * tr + upv.z * tu + dir.z * td);
    const eye = new Vec3(target.x - dir.x * 72, target.y - dir.y * 72, target.z - dir.z * 72);
    const view = Mat4.lookAt(eye, target, up);
    const proj = Mat4.orthographicLh(-32, 32, -32, 32, 1, 140);
    const vp = proj.multiply(view);
    this.shadowLightVPMatrix.set(vp.values);
    this.device.queue.writeBuffer(this.shadowLightVPBuffer, 0, this.shadowLightVPMatrix);
  }
  async setupMaterialsForInstance(inst) {
    const model = inst.model;
    const materials = model.getMaterials();
    if (materials.length === 0)
      throw new Error("Model has no materials");
    const textures = model.getTextures();
    const prefix = `${inst.name}: `;
    const modelId = this.modelInstances.size + 1;
    const texLogicalPath = (texIndex) => texIndex < 0 || texIndex >= textures.length ? null : joinAssetPath(inst.basePath, normalizeAssetPath(textures[texIndex].path));
    const loadTextureByIndex = async (texIndex) => {
      const logicalPath = texLogicalPath(texIndex);
      return logicalPath ? this.createTextureFromLogicalPath(inst, logicalPath) : null;
    };
    const meshVertices = model.getVertices();
    const meshIndices = model.getIndices();
    const headBoneIndex = model.getSkeleton().bones.findIndex((b) => b.name === "\u982D");
    let currentIndexOffset = 0;
    let materialId = 0;
    for (const mat of materials) {
      const indexCount = mat.vertexCount;
      if (indexCount === 0)
        continue;
      materialId++;
      let diffuseTexture = await loadTextureByIndex(mat.diffuseTextureIndex);
      if (!diffuseTexture) {
        console.warn(`${prefix}material "${mat.name}" has no loadable diffuse texture \u2014 using fallback`);
        diffuseTexture = this.fallbackMaterialTexture;
      }
      const materialAlpha = mat.diffuse[3];
      const diffusePath = texLogicalPath(mat.diffuseTextureIndex);
      const alphaSampler = diffusePath ? this.textureAlphaCache.get(diffusePath) : null;
      const stats = materialAlphaStats(meshVertices, meshIndices, currentIndexOffset, indexCount, alphaSampler);
      const sheer = stats.avg < SHEER_ALPHA_THRESHOLD;
      const isTransparent = materialAlpha < 1 - 1e-3 || sheer || stats.translucentFrac > 0.02;
      const castsShadow = (mat.edgeFlag & 4) !== 0;
      let sphereMode = mat.sphereMode === 1 || mat.sphereMode === 2 ? mat.sphereMode : 0;
      let sphereTexture = null;
      if (sphereMode !== 0) {
        sphereTexture = await loadTextureByIndex(mat.sphereTextureIndex);
        if (!sphereTexture)
          sphereMode = 0;
      }
      let toonTexture = null;
      if (mat.sharedToon) {
        toonTexture = this.defaultToonRampTexture;
      } else if (mat.toonTextureIndex >= 0) {
        toonTexture = await loadTextureByIndex(mat.toonTextureIndex);
      }
      const materialUniformBuffer = this.createMaterialUniformBuffer(prefix + mat.name, mat, sphereMode, headBoneIndex);
      inst.gpuBuffers.push(materialUniformBuffer);
      const textureView = diffuseTexture.createView();
      const baseBindGroupEntries = [
        { binding: 0, resource: textureView },
        { binding: 1, resource: { buffer: materialUniformBuffer } },
        { binding: 2, resource: (toonTexture ?? this.fallbackMaterialTexture).createView() },
        { binding: 3, resource: (sphereTexture ?? this.fallbackMaterialTexture).createView() }
      ];
      const bindGroup = this.createMaterialBindGroup(`${prefix}material: ${mat.name}`, baseBindGroupEntries, this.zeroStyleBuffer);
      let outline;
      if ((mat.edgeFlag & 16) !== 0 && mat.edgeSize > 0) {
        const materialUniformData = new Float32Array([
          mat.edgeColor[0],
          mat.edgeColor[1],
          mat.edgeColor[2],
          mat.edgeColor[3],
          mat.edgeSize,
          0,
          0,
          0
        ]);
        const outlineUniformBuffer = this.createUniformBuffer(`${prefix}outline: ${mat.name}`, materialUniformData);
        inst.gpuBuffers.push(outlineUniformBuffer);
        const outlineBindGroup = this.device.createBindGroup({
          label: `${prefix}outline: ${mat.name}`,
          layout: this.outlinePerMaterialBindGroupLayout,
          entries: [
            { binding: 0, resource: { buffer: outlineUniformBuffer } },
            { binding: 1, resource: textureView }
          ]
        });
        outline = { bindGroup: outlineBindGroup };
      }
      const type = isTransparent ? "transparent" : "opaque";
      inst.drawCalls.push({
        type,
        count: indexCount,
        firstIndex: currentIndexOffset,
        bindGroup,
        materialName: mat.name,
        groupId: null,
        baseBindGroupEntries,
        castsShadow,
        outline
      });
      if (this.onRaycast) {
        const pickIdData = new Float32Array([modelId, materialId, 0, 0]);
        const pickIdBuffer = this.createUniformBuffer(`${prefix}pick: ${mat.name}`, pickIdData);
        inst.gpuBuffers.push(pickIdBuffer);
        const pickBindGroup = this.device.createBindGroup({
          label: `${prefix}pick: ${mat.name}`,
          layout: this.pickPerMaterialBindGroupLayout,
          entries: [{ binding: 0, resource: { buffer: pickIdBuffer } }]
        });
        inst.pickDrawCalls.push({ count: indexCount, firstIndex: currentIndexOffset, bindGroup: pickBindGroup });
      }
      currentIndexOffset += indexCount;
    }
    this.sortDrawCalls(inst);
  }
  createMaterialUniformBuffer(label, mat, sphereMode, headBoneIndex) {
    const data = new Float32Array(16);
    data[0] = mat.diffuse[0];
    data[1] = mat.diffuse[1];
    data[2] = mat.diffuse[2];
    data[3] = mat.diffuse[3];
    data[4] = mat.ambient[0];
    data[5] = mat.ambient[1];
    data[6] = mat.ambient[2];
    data[7] = mat.shininess;
    data[8] = mat.specular[0];
    data[9] = mat.specular[1];
    data[10] = mat.specular[2];
    data[11] = sphereMode;
    data[12] = headBoneIndex;
    return this.createUniformBuffer(`material uniform: ${label}`, data);
  }
  createUniformBuffer(label, data) {
    const buffer = this.device.createBuffer({
      label,
      size: data.byteLength,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    this.device.queue.writeBuffer(buffer, 0, data);
    return buffer;
  }
  shouldRenderDrawCall(inst, drawCall) {
    return !inst.hiddenMaterials.has(drawCall.materialName);
  }
  async createTextureFromLogicalPath(inst, logicalPath) {
    const cacheKey = logicalPath;
    const cached = this.textureCache.get(cacheKey);
    if (cached) {
      if (!inst.textureCacheKeys.includes(cacheKey))
        inst.textureCacheKeys.push(cacheKey);
      return cached;
    }
    let buffer;
    try {
      buffer = await inst.assetReader.readBinary(logicalPath);
    } catch (e) {
      console.warn(`[reze] texture read failed: ${logicalPath}`, e instanceof Error ? e.message : e);
      return null;
    }
    let source = null;
    let rgba = null;
    let width;
    let height;
    const isTga = logicalPath.toLowerCase().endsWith(".tga");
    if (!isTga) {
      try {
        source = await createImageBitmap(new Blob([buffer]), { premultiplyAlpha: "none", colorSpaceConversion: "none" });
      } catch {
        source = null;
      }
    }
    if (source) {
      width = source.width;
      height = source.height;
    } else {
      try {
        const img = decodeTga(buffer);
        rgba = img.rgba;
        width = img.width;
        height = img.height;
      } catch (e) {
        console.warn(`[reze] texture decode failed (unsupported format?): ${logicalPath}`, e instanceof Error ? e.message : e);
        return null;
      }
    }
    this.textureAlphaCache.set(cacheKey, buildAlphaSampler(source, rgba, width, height));
    const mipLevelCount = Math.floor(Math.log2(Math.max(width, height))) + 1;
    const texture = this.device.createTexture({
      label: `texture: ${cacheKey}`,
      size: [width, height],
      format: "rgba8unorm-srgb",
      mipLevelCount,
      usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST | GPUTextureUsage.RENDER_ATTACHMENT
    });
    if (source) {
      this.device.queue.copyExternalImageToTexture({ source }, { texture }, [width, height]);
    } else {
      this.device.queue.writeTexture({ texture }, rgba, { bytesPerRow: width * 4, rowsPerImage: height }, [width, height]);
    }
    if (mipLevelCount > 1)
      this.generateMipmaps(texture, mipLevelCount);
    this.textureCache.set(cacheKey, texture);
    inst.textureCacheKeys.push(cacheKey);
    return texture;
  }
  // Bilinear box-filter downsample per level. Reads srgb view (hardware linearizes on sample,
  // re-encodes on write), so intensities are filtered in linear space — matching EEVEE/Blender.
  generateMipmaps(texture, mipLevelCount) {
    if (!this.mipBlitPipeline || !this.mipBlitSampler) {
      this.mipBlitSampler = this.device.createSampler({
        magFilter: "linear",
        minFilter: "linear",
        addressModeU: "clamp-to-edge",
        addressModeV: "clamp-to-edge"
      });
      const module = this.device.createShaderModule({
        label: "mipmap blit",
        code: MIPMAP_BLIT_SHADER_WGSL
      });
      this.mipBlitPipeline = this.device.createRenderPipeline({
        label: "mipmap blit pipeline",
        layout: "auto",
        vertex: { module, entryPoint: "vs" },
        fragment: { module, entryPoint: "fs", targets: [{ format: "rgba8unorm-srgb" }] },
        primitive: { topology: "triangle-list" }
      });
    }
    const encoder = this.device.createCommandEncoder({ label: "mipgen" });
    for (let level = 1; level < mipLevelCount; level++) {
      const srcView = texture.createView({ baseMipLevel: level - 1, mipLevelCount: 1 });
      const dstView = texture.createView({ baseMipLevel: level, mipLevelCount: 1 });
      const bindGroup = this.device.createBindGroup({
        layout: this.mipBlitPipeline.getBindGroupLayout(0),
        entries: [
          { binding: 0, resource: srcView },
          { binding: 1, resource: this.mipBlitSampler }
        ]
      });
      const pass = encoder.beginRenderPass({
        colorAttachments: [
          { view: dstView, clearValue: { r: 0, g: 0, b: 0, a: 0 }, loadOp: "clear", storeOp: "store" }
        ]
      });
      pass.setPipeline(this.mipBlitPipeline);
      pass.setBindGroup(0, bindGroup);
      pass.draw(3);
      pass.end();
    }
    this.device.queue.submit([encoder.finish()]);
  }
  renderGround(pass) {
    if (!this.hasGround || !this.groundVertexBuffer || !this.groundIndexBuffer || !this.groundDrawCall)
      return;
    pass.setPipeline(this.groundShadowPipeline);
    pass.setVertexBuffer(0, this.groundVertexBuffer);
    pass.setIndexBuffer(this.groundIndexBuffer, "uint16");
    pass.setBindGroup(0, this.groundDrawCall.bindGroup);
    pass.drawIndexed(this.groundDrawCall.count, 1, this.groundDrawCall.firstIndex, 0, 0);
  }
  performRaycast(screenX, screenY) {
    if (!this.onRaycast || this.modelInstances.size === 0) {
      this.onRaycast?.("", null, null, screenX, screenY);
      return;
    }
    const dpr = window.devicePixelRatio || 1;
    this.pendingPick = { x: Math.floor(screenX * dpr), y: Math.floor(screenY * dpr) };
  }
  renderSelectionPasses(encoder, swapchainView) {
    if (!this.selectedMaterial || !this.selectionEdgeBindGroup)
      return;
    const inst = this.modelInstances.get(this.selectedMaterial.modelName);
    if (!inst)
      return;
    const target = this.selectedMaterial.materialName;
    const draw = inst.drawCalls.find((d) => (d.type === "opaque" || d.type === "transparent") && d.materialName === target);
    if (!draw || !this.shouldRenderDrawCall(inst, draw))
      return;
    const mpass = encoder.beginRenderPass(this.selectionMaskPassDescriptor);
    mpass.setPipeline(this.selectionMaskPipeline);
    mpass.setBindGroup(0, this.outlinePerFrameBindGroup);
    mpass.setBindGroup(1, inst.mainPerInstanceBindGroup);
    mpass.setVertexBuffer(0, inst.vertexBuffer);
    mpass.setVertexBuffer(1, inst.jointsBuffer);
    mpass.setVertexBuffer(2, inst.weightsBuffer);
    mpass.setIndexBuffer(inst.indexBuffer, "uint32");
    mpass.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
    mpass.end();
    const edgeAttachment = this.selectionEdgePassDescriptor.colorAttachments[0];
    edgeAttachment.view = swapchainView;
    const epass = encoder.beginRenderPass(this.selectionEdgePassDescriptor);
    epass.setPipeline(this.selectionEdgePipeline);
    epass.setBindGroup(0, this.selectionEdgeBindGroup);
    epass.draw(3);
    epass.end();
  }
  // Writes gizmo transform = T(bonePos) · R(boneWorldRot) · S(GIZMO_WORLD_SIZE),
  // then runs 6 triangle-list draws (3 axes + 3 rings). Local-axes mode: rotation
  // aligns rings with the bone's current world orientation, so clicking a ring
  // rotates around that bone's natural axis.
  renderGizmoPass(encoder, swapchainView) {
    if (!this.selectedBone || !this.camera)
      return;
    const inst = this.modelInstances.get(this.selectedBone.modelName);
    if (!inst)
      return;
    const worldMats = inst.model.getWorldMatrices();
    if (this.selectedBone.boneIndex >= worldMats.length)
      return;
    const boneMat = worldMats[this.selectedBone.boneIndex];
    const bonePos = boneMat.getPosition();
    const q = boneMat.toQuat().normalize();
    const s = _Engine.GIZMO_WORLD_SIZE;
    const xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    const u = new Float32Array(20);
    u[0] = s * (1 - 2 * (yy + zz));
    u[1] = s * 2 * (xy + wz);
    u[2] = s * 2 * (xz - wy);
    u[3] = 0;
    u[4] = s * 2 * (xy - wz);
    u[5] = s * (1 - 2 * (xx + zz));
    u[6] = s * 2 * (yz + wx);
    u[7] = 0;
    u[8] = s * 2 * (xz + wy);
    u[9] = s * 2 * (yz - wx);
    u[10] = s * (1 - 2 * (xx + yy));
    u[11] = 0;
    u[12] = bonePos.x;
    u[13] = bonePos.y;
    u[14] = bonePos.z;
    u[15] = 1;
    u[16] = this.canvas.width;
    u[17] = this.canvas.height;
    u[18] = _Engine.GIZMO_THICKNESS_PX;
    u[19] = 0;
    this.device.queue.writeBuffer(this.gizmoTransformBuffer, 0, u);
    const att = this.gizmoPassDescriptor.colorAttachments[0];
    att.view = swapchainView;
    const pass = encoder.beginRenderPass(this.gizmoPassDescriptor);
    pass.setPipeline(this.gizmoPipeline);
    pass.setBindGroup(0, this.gizmoBindGroup0);
    pass.setVertexBuffer(0, this.gizmoVertexBuffer);
    for (const d of this.gizmoDraws) {
      pass.setBindGroup(1, this.gizmoColorBindGroups[d.color]);
      pass.draw(d.count, 1, d.first, 0);
    }
    pass.end();
  }
  // ──────────────────────────────────────────────────────────────────
  // Gizmo drag — hit test + input handlers + rotation/translation math
  // ──────────────────────────────────────────────────────────────────
  rotateVec3ByQuat(v, q) {
    const tx = 2 * (q.y * v.z - q.z * v.y);
    const ty = 2 * (q.z * v.x - q.x * v.z);
    const tz = 2 * (q.x * v.y - q.y * v.x);
    return new Vec3(v.x + q.w * tx + (q.y * tz - q.z * ty), v.y + q.w * ty + (q.z * tx - q.x * tz), v.z + q.w * tz + (q.x * ty - q.y * tx));
  }
  unproject(invVP, ndcX, ndcY, ndcZ) {
    const m = invVP.values;
    const x = m[0] * ndcX + m[4] * ndcY + m[8] * ndcZ + m[12];
    const y = m[1] * ndcX + m[5] * ndcY + m[9] * ndcZ + m[13];
    const z = m[2] * ndcX + m[6] * ndcY + m[10] * ndcZ + m[14];
    const w = m[3] * ndcX + m[7] * ndcY + m[11] * ndcZ + m[15];
    if (Math.abs(w) < 1e-9)
      return null;
    return new Vec3(x / w, y / w, z / w);
  }
  // World-space ray from camera through a canvas pixel. Uses WebGPU's NDC z ∈ [0,1].
  buildMouseRay(px, py) {
    if (!this.camera)
      return null;
    const width = this.canvas.clientWidth;
    const height = this.canvas.clientHeight;
    if (width <= 0 || height <= 0)
      return null;
    const ndcX = px / width * 2 - 1;
    const ndcY = -(py / height * 2 - 1);
    const view = this.camera.getViewMatrix();
    const proj = this.camera.getProjectionMatrix();
    const invVP = proj.multiply(view).inverse();
    const near = this.unproject(invVP, ndcX, ndcY, 0);
    const far = this.unproject(invVP, ndcX, ndcY, 1);
    if (!near || !far)
      return null;
    return { origin: near, dir: far.subtract(near).normalize() };
  }
  // Finds the closest gizmo handle to the mouse ray, within `worldThreshold`.
  // `worldAxes[i]` is the i-th local axis rotated into world by bone world rotation.
  hitTestGizmo(ray, bonePos, gizmoSize, worldThreshold, worldAxes) {
    let bestKind = null;
    let bestAxis = 0;
    let bestDist = worldThreshold;
    const axisHitStart = gizmoSize * (_Engine.GIZMO_RING_RADIUS + 0.05);
    const axisHitEnd = gizmoSize * _Engine.GIZMO_AXIS_LENGTH;
    for (let i = 0; i < 3; i++) {
      const segA = bonePos.add(worldAxes[i].scale(axisHitStart));
      const segB = bonePos.add(worldAxes[i].scale(axisHitEnd));
      const d = this.distSegmentRay(segA, segB, ray.origin, ray.dir);
      if (d < bestDist) {
        bestDist = d;
        bestKind = "axis";
        bestAxis = i;
      }
    }
    const ringR = gizmoSize * _Engine.GIZMO_RING_RADIUS;
    for (let i = 0; i < 3; i++) {
      const n = worldAxes[i];
      const denom = ray.dir.dot(n);
      if (Math.abs(denom) < 1e-6)
        continue;
      const t = bonePos.subtract(ray.origin).dot(n) / denom;
      if (t < 0)
        continue;
      const hit = ray.origin.add(ray.dir.scale(t));
      const rel = hit.subtract(bonePos);
      const radial = rel.subtract(n.scale(rel.dot(n)));
      const radius = radial.length();
      const d = Math.abs(radius - ringR);
      if (d < bestDist) {
        bestDist = d;
        bestKind = "ring";
        bestAxis = i;
      }
    }
    return bestKind ? { kind: bestKind, axis: bestAxis } : null;
  }
  // Shortest distance between segment [A, B] and ray (origin, dir-unit).
  distSegmentRay(A, B, rayO, rayD) {
    const u = B.subtract(A);
    const w = A.subtract(rayO);
    const a = u.dot(u);
    const b = u.dot(rayD);
    const d = u.dot(w);
    const e = rayD.dot(w);
    const denom = a - b * b;
    let sc, tc;
    if (Math.abs(denom) < 1e-9) {
      sc = 0;
      tc = e;
    } else {
      sc = (b * e - d) / denom;
      tc = (a * e - b * d) / denom;
    }
    sc = Math.max(0, Math.min(1, sc));
    if (tc < 0)
      tc = 0;
    const ps = new Vec3(A.x + sc * u.x, A.y + sc * u.y, A.z + sc * u.z);
    const pr = new Vec3(rayO.x + tc * rayD.x, rayO.y + tc * rayD.y, rayO.z + tc * rayD.z);
    return ps.subtract(pr).length();
  }
  // Line-line closest point: returns the parameter t on line (A, dir) where the
  // closest approach to the ray is. Used by axis-translation drag so frame N
  // reads a signed delta vs the mouse-down snapshot.
  closestParamOnAxisLine(A, dir, rayO, rayD) {
    const w = A.subtract(rayO);
    const b = dir.dot(rayD);
    const d = dir.dot(w);
    const e = rayD.dot(w);
    const denom = 1 - b * b;
    if (Math.abs(denom) < 1e-9)
      return -d;
    return (b * e - d) / denom;
  }
  // Ray-vs-plane (point bonePos, normal n). Returns the hit point or null.
  rayPlane(rayO, rayD, bonePos, n) {
    const denom = rayD.dot(n);
    if (Math.abs(denom) < 1e-6)
      return null;
    const t = bonePos.subtract(rayO).dot(n) / denom;
    if (t < 0)
      return null;
    return rayO.add(rayD.scale(t));
  }
  // 2D angle of `hit` around `bonePos` in a plane spanned by (u, v). Basis vectors
  // are snapshotted at drag start so the angle frame is stable even if the bone
  // (and gizmo visual) rotates during the drag.
  angleInRingPlane(hit, bonePos, u, v) {
    const rel = hit.subtract(bonePos);
    return Math.atan2(rel.dot(v), rel.dot(u));
  }
  renderPickPass(encoder) {
    if (!this.pendingPick || !this.pickTexture || !this.pickDepthTexture)
      return;
    const pass = encoder.beginRenderPass({
      colorAttachments: [
        {
          view: this.pickTexture.createView(),
          clearValue: { r: 0, g: 0, b: 0, a: 0 },
          loadOp: "clear",
          storeOp: "store"
        }
      ],
      depthStencilAttachment: {
        view: this.pickDepthTexture.createView(),
        depthClearValue: 1,
        depthLoadOp: "clear",
        depthStoreOp: "store"
      }
    });
    pass.setPipeline(this.pickPipeline);
    pass.setBindGroup(0, this.pickPerFrameBindGroup);
    this.forEachInstance((inst) => {
      if (!inst.model.visible)
        return;
      pass.setVertexBuffer(0, inst.vertexBuffer);
      pass.setVertexBuffer(1, inst.jointsBuffer);
      pass.setVertexBuffer(2, inst.weightsBuffer);
      pass.setIndexBuffer(inst.indexBuffer, "uint32");
      pass.setBindGroup(1, inst.pickPerInstanceBindGroup);
      for (const draw of inst.pickDrawCalls) {
        pass.setBindGroup(2, draw.bindGroup);
        pass.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
      }
    });
    pass.end();
    const px = Math.min(this.pendingPick.x, this.pickTexture.width - 1);
    const py = Math.min(this.pendingPick.y, this.pickTexture.height - 1);
    encoder.copyTextureToBuffer({ texture: this.pickTexture, origin: { x: Math.max(0, px), y: Math.max(0, py) } }, { buffer: this.pickReadbackBuffer, bytesPerRow: 256 }, { width: 1, height: 1 });
  }
  async resolvePickResult(screenX, screenY) {
    if (!this.onRaycast)
      return;
    await this.pickReadbackBuffer.mapAsync(GPUMapMode.READ);
    const data = new Uint8Array(this.pickReadbackBuffer.getMappedRange());
    const modelId = data[0];
    const materialId = data[1];
    const boneId = data[2];
    this.pickReadbackBuffer.unmap();
    if (modelId === 0) {
      this.onRaycast("", null, null, screenX, screenY);
      return;
    }
    let idx = 1;
    let hitModel = "";
    for (const [name] of this.modelInstances) {
      if (idx === modelId) {
        hitModel = name;
        break;
      }
      idx++;
    }
    let hitMaterial = null;
    let hitBone = null;
    if (hitModel) {
      const inst = this.modelInstances.get(hitModel);
      if (inst) {
        const materials = inst.model.getMaterials();
        let matIdx = 0;
        for (const mat of materials) {
          if (mat.vertexCount === 0)
            continue;
          matIdx++;
          if (matIdx === materialId) {
            hitMaterial = mat.name;
            break;
          }
        }
        const bones = inst.model.getSkeleton().bones;
        if (boneId < bones.length)
          hitBone = bones[boneId].name;
      }
    }
    this.onRaycast(hitModel, hitMaterial, hitBone, screenX, screenY);
  }
  render() {
    if (!this.multisampleTexture || !this.camera || !this.device)
      return;
    const currentTime = performance.now();
    const deltaTime = this.lastFrameTime > 0 ? (currentTime - this.lastFrameTime) / 1e3 : 0.016;
    this.lastFrameTime = currentTime;
    this.renderWithDelta(deltaTime);
  }
  /**
   * Render one frame advancing every clock — animation, physics, tweens, and the
   * camera VMD — by exactly `deltaSeconds`, independent of wall time. This is the
   * offline-rendering primitive (video export): call it N times with 1/fps and the
   * result is deterministic whether the machine renders faster or slower than
   * realtime. Also resets the realtime clock so a later render() (returning to the
   * live loop) doesn't see the export's wall-clock gap as one giant delta.
   */
  renderFrame(deltaSeconds) {
    if (!this.multisampleTexture || !this.camera || !this.device)
      return;
    this.lastFrameTime = performance.now();
    this.renderWithDelta(deltaSeconds);
  }
  renderWithDelta(deltaTime) {
    const tFrame = performance.now();
    this.frameAnimMsRaw = 0;
    this.framePhysicsMsRaw = 0;
    if (this.resizePending) {
      this.resizePending = false;
      this.handleResize();
    }
    const hasModels = this.modelInstances.size > 0;
    if (hasModels) {
      this.updateInstances(deltaTime);
      this.updateSkinMatrices();
      if (this.cameraTargetModel) {
        const m = this.cameraTargetModel;
        const pos = m.getBoneWorldPosition(this.cameraTargetBoneName);
        let px = m.position.x;
        let py = m.position.y;
        let pz = m.position.z;
        if (pos) {
          const s = m.scale;
          pos.setXYZ(pos.x * s, pos.y * s, pos.z * s);
          Quat.rotateVecInto(m.rotation, pos, pos);
          px += pos.x;
          py += pos.y;
          pz += pos.z;
        }
        px += this.cameraTargetOffset.x;
        py += this.cameraTargetOffset.y;
        pz += this.cameraTargetOffset.z;
        const tau = this.cameraFollowSmoothing;
        if (tau > 0 && this.cameraFollowSeeded) {
          const k = 1 - Math.exp(-deltaTime / tau);
          const f = this.cameraFollowPos;
          f.x += (px - f.x) * k;
          f.y += (py - f.y) * k;
          f.z += (pz - f.z) * k;
          this.camera.target.x = f.x;
          this.camera.target.y = f.y;
          this.camera.target.z = f.z;
        } else {
          this.cameraFollowPos.setXYZ(px, py, pz);
          this.cameraFollowSeeded = true;
          this.camera.target.x = px;
          this.camera.target.y = py;
          this.camera.target.z = pz;
        }
      }
    }
    if (this.camera.vmdDriven && this.cameraAnimation) {
      const pose = this.cameraAnimation.sample(this.cameraClockTime());
      if (pose)
        this.camera.setVmdPose(pose);
    }
    this.updateCameraUniforms();
    this.updateShadowLightVP();
    const encoder = this.device.createCommandEncoder();
    if (hasModels)
      this.dispatchMorphCompute(encoder);
    if (hasModels || this.shadowMapPopulated) {
      const sp = encoder.beginRenderPass({
        colorAttachments: [],
        depthStencilAttachment: {
          view: this.shadowMapDepthView,
          depthClearValue: 1,
          depthLoadOp: "clear",
          depthStoreOp: "store"
        }
      });
      sp.setPipeline(this.shadowDepthPipeline);
      this.forEachInstance((inst) => {
        if (inst.model.visible)
          this.drawInstanceShadow(sp, inst);
      });
      sp.end();
      this.shadowMapPopulated = hasModels;
    }
    const pass = encoder.beginRenderPass(this.renderPassDescriptor);
    if (hasModels)
      this.forEachInstance((inst) => {
        if (inst.model.visible)
          this.renderModelOpaquePhase(pass, inst);
      });
    if (this.hasGround)
      this.renderGround(pass);
    if (hasModels)
      this.forEachInstance((inst) => {
        if (inst.model.visible)
          this.renderModelTransparentPhase(pass, inst);
      });
    pass.end();
    if (this.bloomBlitBindGroup && this.compositeBindGroup && this.bloomMipCount > 0) {
      const bloomAtt = this.bloomPassDescriptor.colorAttachments;
      bloomAtt[0].view = this.bloomDownMipViews[0];
      const pBlit = encoder.beginRenderPass(this.bloomPassDescriptor);
      pBlit.setPipeline(this.bloomBlitPipeline);
      pBlit.setBindGroup(0, this.bloomBlitBindGroup);
      pBlit.draw(3);
      pBlit.end();
      for (let i = 1; i < this.bloomMipCount; i++) {
        bloomAtt[0].view = this.bloomDownMipViews[i];
        const p = encoder.beginRenderPass(this.bloomPassDescriptor);
        p.setPipeline(this.bloomDownsamplePipeline);
        p.setBindGroup(0, this.bloomDownsampleBindGroups[i - 1]);
        p.draw(3);
        p.end();
      }
      const upSteps = this.bloomUpsampleBindGroups.length;
      const topIdx = this.bloomMipCount - 2;
      for (let k = 0; k < upSteps; k++) {
        const levelIdx = topIdx - k;
        bloomAtt[0].view = this.bloomUpMipViews[levelIdx];
        const p = encoder.beginRenderPass(this.bloomPassDescriptor);
        p.setPipeline(this.bloomUpsamplePipeline);
        p.setBindGroup(0, this.bloomUpsampleBindGroups[k]);
        p.draw(3);
        p.end();
      }
    }
    const swapchainView = this.context.getCurrentTexture().createView();
    const compositeAttachment = this.compositePassDescriptor.colorAttachments[0];
    compositeAttachment.view = swapchainView;
    const cpass = encoder.beginRenderPass(this.compositePassDescriptor);
    const compositePipeline = this.viewTransform.gamma === 1 ? this.compositePipelineIdentity : this.compositePipelineGamma;
    cpass.setPipeline(compositePipeline);
    cpass.setBindGroup(0, this.compositeBindGroup);
    cpass.draw(3);
    cpass.end();
    if (this.selectedMaterial && hasModels)
      this.renderSelectionPasses(encoder, swapchainView);
    if (this.selectedBone && hasModels)
      this.renderGizmoPass(encoder, swapchainView);
    const pick = this.pendingPick;
    if (pick && hasModels)
      this.renderPickPass(encoder);
    this.device.queue.submit([encoder.finish()]);
    const renderOnly = performance.now() - tFrame - this.frameAnimMsRaw - this.framePhysicsMsRaw;
    this.cpuRenderMs += (renderOnly - this.cpuRenderMs) * 0.1;
    if (pick) {
      this.pendingPick = null;
      const dpr = window.devicePixelRatio || 1;
      this.resolvePickResult(pick.x / dpr, pick.y / dpr);
    }
    this.updateStats(deltaTime * 1e3);
  }
  drawInstanceShadow(sp, inst) {
    sp.setBindGroup(0, inst.shadowBindGroup);
    sp.setVertexBuffer(0, inst.vertexBuffer);
    sp.setVertexBuffer(1, inst.jointsBuffer);
    sp.setVertexBuffer(2, inst.weightsBuffer);
    sp.setIndexBuffer(inst.indexBuffer, "uint32");
    for (const draw of inst.shadowDrawCalls) {
      if (!this.shouldRenderDrawCall(inst, draw))
        continue;
      sp.setBindGroup(1, draw.bindGroup);
      sp.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
    }
  }
  // ─── Style group API ──────────────────────────────────────────────
  // Two-tier edits: applyStyleGroups/upsert = topology (async compile + pipeline swap,
  // fallback-on-error, per-group stale guard); setStyleParam = adjust (instant uniform
  // write). Overlay-first: grouped materials render via their group's compiled graph;
  // ungrouped ones keep the hand-written preset path. See docs/style-groups-spec.md.
  /** Read a model's current style groups (including auto-created defaults) for editor
   *  round-trip. The host owns group state; this is bootstrap/read, not a second store. */
  getStyleGroups(modelName) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return [];
    return [...inst.styleGroups.values()].map((g) => g.group);
  }
  /**
   * Create default style groups from each material's resolved style category — `overrides`
   * (material name → category) first, then the built-in JP/CN/EN name hints. So a
   * standard-named model auto-groups with no overrides; a custom-named one passes a map for
   * the materials the hints miss. Unmatched materials (no override, no hint) stay ungrouped
   * (neutral default). The category picks the default graph + render-class + alpha-mode.
   * Resolves after grouping AND the async compiles, so `getStyleGroups` is then populated.
   */
  async autoStyleGroups(modelName, overrides) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return { ok: false, groups: [], unknownMaterials: [], conflicts: [] };
    const buckets = /* @__PURE__ */ new Map();
    for (const dc of inst.drawCalls) {
      if (!dc.baseBindGroupEntries)
        continue;
      const preset = resolvePreset(dc.materialName, overrides);
      if (!preset)
        continue;
      const arr = buckets.get(preset) ?? [];
      if (!arr.includes(dc.materialName))
        arr.push(dc.materialName);
      buckets.set(preset, arr);
    }
    const groups = [];
    for (const [preset, materials] of buckets) {
      const info = PRESET_GROUP_INFO[preset];
      if (!info)
        continue;
      groups.push({
        id: preset,
        label: info.graph.name,
        materials,
        graph: info.graph,
        renderClass: info.renderClass,
        alphaMode: info.alphaMode
      });
    }
    return this.applyStyleGroups(modelName, groups);
  }
  /**
   * Replace a model's full style-group set. Unchanged groups (same graph + renderClass +
   * alphaMode) keep their pipeline; new/changed ones compile and swap; removed ones are
   * torn down and their materials revert to the ungrouped hand-shader path. A group whose
   * compile fails is not installed and its materials stay ungrouped (fallback-on-error).
   */
  async applyStyleGroups(modelName, groups) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return { ok: false, groups: [], unknownMaterials: [], conflicts: [] };
    const modelMaterials = new Set(inst.drawCalls.map((d) => d.materialName));
    const claimed = /* @__PURE__ */ new Map();
    const conflicts = /* @__PURE__ */ new Set();
    const unknownMaterials = /* @__PURE__ */ new Set();
    for (const g of groups) {
      for (const m of g.materials) {
        if (!modelMaterials.has(m))
          unknownMaterials.add(m);
        if (claimed.has(m))
          conflicts.add(m);
        claimed.set(m, g.id);
      }
    }
    const nextIds = new Set(groups.map((g) => g.id));
    for (const [id, install] of inst.styleGroups) {
      if (!nextIds.has(id)) {
        inst.styleGroupGen.set(id, (inst.styleGroupGen.get(id) ?? 0) + 1);
        install.uniformBuffer.destroy();
        inst.styleGroups.delete(id);
      }
    }
    const groupResults = [];
    for (const g of groups) {
      const r = await this.compileAndInstallGroup(inst, g);
      groupResults.push({ groupId: g.id, diagnostics: r.diagnostics, ok: r.ok });
    }
    this.assignDrawCallGroups(inst, claimed);
    return {
      ok: groupResults.every((r) => r.ok),
      groups: groupResults,
      unknownMaterials: [...unknownMaterials],
      conflicts: [...conflicts]
    };
  }
  /** Add or replace a single style group by id. `opts` may carry a `previewNode` for the
   *  editor's node-output preview workflow. */
  async upsertStyleGroup(modelName, group, opts) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return { ok: false, diagnostics: [{ severity: "error", message: `unknown model "${modelName}"` }], slotMap: [] };
    const r = await this.compileAndInstallGroup(inst, group, opts);
    this.assignDrawCallGroups(inst, this.currentClaims(inst));
    return r;
  }
  /** Remove a style group; its materials revert to the ungrouped hand-shader path. */
  removeStyleGroup(modelName, groupId) {
    const inst = this.modelInstances.get(modelName);
    const install = inst?.styleGroups.get(groupId);
    if (!inst || !install)
      return;
    inst.styleGroupGen.set(groupId, (inst.styleGroupGen.get(groupId) ?? 0) + 1);
    install.uniformBuffer.destroy();
    inst.styleGroups.delete(groupId);
    this.assignDrawCallGroups(inst, this.currentClaims(inst));
  }
  /** Clear all style groups on a model — every material returns to the hand-shader path. */
  resetStyleGroups(modelName) {
    const inst = this.modelInstances.get(modelName);
    if (!inst)
      return;
    for (const [id, install] of inst.styleGroups) {
      inst.styleGroupGen.set(id, (inst.styleGroupGen.get(id) ?? 0) + 1);
      install.uniformBuffer.destroy();
    }
    inst.styleGroups.clear();
    this.assignDrawCallGroups(inst, /* @__PURE__ */ new Map());
  }
  /** Instant adjust-tier write: set one exposed slider on a group's applied graph. */
  setStyleParam(modelName, groupId, paramId, value) {
    const install = this.modelInstances.get(modelName)?.styleGroups.get(groupId);
    const styleSlot = install?.slotMap.find((s) => s.id === paramId);
    if (!install || !styleSlot)
      return false;
    if (styleSlot.kind === "float") {
      if (typeof value !== "number")
        return false;
      const offset = styleSlot.vec4Index * 16 + ["x", "y", "z", "w"].indexOf(styleSlot.component) * 4;
      this.device.queue.writeBuffer(install.uniformBuffer, offset, new Float32Array([value]));
    } else {
      if (typeof value === "number")
        return false;
      this.device.queue.writeBuffer(install.uniformBuffer, styleSlot.vec4Index * 16, new Float32Array(value));
    }
    return true;
  }
  // Materials claimed by the model's currently-installed groups (for upsert/remove paths;
  // applyStyleGroups derives claims from its input array instead).
  currentClaims(inst) {
    const claimed = /* @__PURE__ */ new Map();
    for (const install of inst.styleGroups.values())
      for (const m of install.group.materials)
        claimed.set(m, install.group.id);
    return claimed;
  }
  // Compile a group's graph → WGSL → pipeline(s), install keyed by group id. Reuses the
  // install (pipeline + uniform buffer) when the graph/integration is byte-unchanged.
  async compileAndInstallGroup(inst, group, opts) {
    const renderClass = group.renderClass ?? "auto";
    const alphaMode = group.alphaMode ?? "opaque";
    const signature = JSON.stringify({ g: group.graph, rc: renderClass, am: alphaMode, o: opts?.previewNode ?? null });
    const existing = inst.styleGroups.get(group.id);
    if (existing && existing.signature === signature) {
      existing.group = group;
      return { ok: true, diagnostics: [], slotMap: existing.slotMap };
    }
    const result = compileGraph(group.graph, { ...opts, renderClass, alphaMode });
    if (!result.ok)
      return { ok: false, diagnostics: result.diagnostics, slotMap: result.slotMap };
    const generation = (inst.styleGroupGen.get(group.id) ?? 0) + 1;
    inst.styleGroupGen.set(group.id, generation);
    this.device.pushErrorScope("validation");
    const module = this.device.createShaderModule({ label: `style group: ${group.id} (${renderClass})`, code: result.wgsl });
    const info = await module.getCompilationInfo();
    const scopeError = await this.device.popErrorScope();
    const diagnostics = [...result.diagnostics];
    for (const msg of info.messages) {
      if (msg.type !== "error")
        continue;
      diagnostics.push({ severity: "error", nodeId: nodeIdForWgslLine(result.wgsl, msg.lineNum), message: `WGSL: ${msg.message}` });
    }
    if (diagnostics.some((d) => d.severity === "error") || scopeError) {
      if (scopeError && !diagnostics.some((d) => d.severity === "error"))
        diagnostics.push({ severity: "error", message: `WGSL: ${scopeError.message}` });
      return { ok: false, diagnostics, slotMap: result.slotMap };
    }
    let pipeline;
    let pipelineNoDepthWrite;
    let overEyesPipeline;
    try {
      pipeline = await this.createRenderClassPipeline(renderClass, module, false);
      pipelineNoDepthWrite = await this.createRenderClassPipeline(renderClass, module, false, false);
      if (renderClass === "hair")
        overEyesPipeline = await this.createRenderClassPipeline(renderClass, module, true);
    } catch (e) {
      diagnostics.push({ severity: "error", message: `pipeline creation failed: ${e.message}` });
      return { ok: false, diagnostics, slotMap: result.slotMap };
    }
    if (inst.styleGroupGen.get(group.id) !== generation) {
      diagnostics.push({ severity: "warning", message: "superseded by a newer edit \u2014 result discarded" });
      return { ok: false, diagnostics, slotMap: result.slotMap };
    }
    const uniformBuffer = existing?.uniformBuffer ?? this.device.createBuffer({
      label: `style uniforms: ${group.id}`,
      size: 256,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST
    });
    inst.styleGroups.set(group.id, {
      group,
      renderClass,
      alphaMode,
      pipeline,
      pipelineNoDepthWrite,
      overEyesPipeline,
      uniformBuffer,
      slotMap: result.slotMap,
      signature
    });
    this.writeGroupDefaults(uniformBuffer, group, result.slotMap);
    return { ok: true, diagnostics, slotMap: result.slotMap };
  }
  // Rebind each material draw call to its (successfully-installed) group's uniform buffer,
  // or the zero buffer when ungrouped, then re-sort by render-class draw order.
  assignDrawCallGroups(inst, claimed) {
    inst.materialToGroup.clear();
    for (const dc of inst.drawCalls) {
      if (!dc.baseBindGroupEntries)
        continue;
      const wantId = claimed.get(dc.materialName);
      const install = wantId ? inst.styleGroups.get(wantId) : void 0;
      const groupId = install ? wantId : null;
      if (groupId)
        inst.materialToGroup.set(dc.materialName, groupId);
      if (dc.groupId === groupId)
        continue;
      dc.groupId = groupId;
      dc.bindGroup = this.createMaterialBindGroup(`material: ${dc.materialName}`, dc.baseBindGroupEntries, install ? install.uniformBuffer : this.zeroStyleBuffer);
    }
    this.sortDrawCalls(inst);
  }
  writeGroupDefaults(buffer, group, slotMap) {
    const data = new Float32Array(64);
    for (const styleSlot of slotMap) {
      const param = group.graph.params?.find((p) => p.id === styleSlot.id);
      if (!param)
        continue;
      const base = styleSlot.vec4Index * 4;
      if (styleSlot.kind === "float" && typeof param.default === "number") {
        data[base + ["x", "y", "z", "w"].indexOf(styleSlot.component)] = param.default;
      } else if (styleSlot.kind === "color" && typeof param.default !== "number") {
        data.set(param.default.slice(0, 3), base);
      }
    }
    this.device.queue.writeBuffer(buffer, 0, data);
  }
  // Draw-order rank within a bucket: eye stamps before hair reads. Purely from the group's
  // render-class — ungrouped materials are neutral (rank 0, no stencil interplay).
  drawCallRank(inst, dc) {
    const rc = dc.groupId ? inst.styleGroups.get(dc.groupId)?.renderClass ?? "auto" : "auto";
    return rc === "hair" ? 2 : rc === "eye" ? 1 : 0;
  }
  sortDrawCalls(inst) {
    const typeOrder = {
      opaque: 0,
      "opaque-outline": 1,
      transparent: 2,
      "transparent-outline": 3,
      ground: 4
    };
    inst.drawCalls.sort((a, b) => typeOrder[a.type] - typeOrder[b.type] || this.drawCallRank(inst, a) - this.drawCallRank(inst, b));
    inst.shadowDrawCalls = inst.drawCalls.filter((d) => (d.type === "opaque" || d.type === "transparent") && d.castsShadow === true);
  }
  /**
   * Render-class pipeline state. A group's compiled graph swaps the fragment shading; the
   * render-class owns pass integration (stencil interplay, depth bias, cull). auto = plain;
   * eye = stamp + front cull + bias; hair = stencil-test (+ the over-eyes variant).
   */
  createRenderClassPipeline(renderClass, module, overEyes, depthWrite = true) {
    const base = {
      label: `style ${renderClass}${overEyes ? " (over eyes)" : ""}`,
      layout: this.mainPipelineLayout,
      vertex: { module, buffers: this.fullVertexBufferLayouts },
      primitive: { cullMode: renderClass === "eye" ? "front" : "none" },
      multisample: { count: _Engine.MULTISAMPLE_COUNT }
    };
    const plainDepth = {
      format: "depth24plus-stencil8",
      depthWriteEnabled: depthWrite,
      depthCompare: "less-equal"
    };
    let depthStencil = plainDepth;
    let constants;
    if (renderClass === "hair" && !overEyes) {
      depthStencil = {
        ...plainDepth,
        stencilFront: { compare: "not-equal", failOp: "keep", depthFailOp: "keep", passOp: "keep" },
        stencilBack: { compare: "not-equal", failOp: "keep", depthFailOp: "keep", passOp: "keep" },
        stencilReadMask: 255,
        stencilWriteMask: 0
      };
    } else if (renderClass === "hair" && overEyes) {
      constants = { IS_OVER_EYES: 1 };
      depthStencil = {
        format: "depth24plus-stencil8",
        depthWriteEnabled: false,
        depthCompare: "less-equal",
        stencilFront: { compare: "equal", failOp: "keep", depthFailOp: "keep", passOp: "keep" },
        stencilBack: { compare: "equal", failOp: "keep", depthFailOp: "keep", passOp: "keep" },
        stencilReadMask: 255,
        stencilWriteMask: 0
      };
    } else if (renderClass === "eye") {
      depthStencil = {
        ...plainDepth,
        depthBias: -5e-5,
        depthBiasSlopeScale: 0,
        depthBiasClamp: 0,
        stencilFront: { compare: "always", failOp: "keep", depthFailOp: "keep", passOp: "replace" },
        stencilBack: { compare: "always", failOp: "keep", depthFailOp: "keep", passOp: "replace" },
        stencilReadMask: 255,
        stencilWriteMask: 255
      };
    }
    return this.device.createRenderPipelineAsync({
      ...base,
      fragment: { module, constants, targets: this.sceneTargets },
      depthStencil
    });
  }
  // Pipeline for a material draw call: its group's compiled pipeline when grouped, else
  // the neutral base (ungrouped materials render the default graph). Transparent-bucket
  // draws use the SAME depth-write-on pipeline — babylon-mmd's forceDepthWrite
  // blending (see renderModelTransparentPhase for the trade-off record).
  pipelineForDrawCall(inst, dc) {
    if (dc.groupId) {
      const install = inst.styleGroups.get(dc.groupId);
      if (install)
        return install.pipeline;
    }
    return this.neutralPipeline;
  }
  /**
   * Draw every material of a given type (`opaque` or `transparent`) using the main
   * pipeline(s), and — babylon-mmd's per-mesh outline stage — each edge-flagged
   * material's inverted hull IMMEDIATELY after its color draw. Interleaving is what
   * makes outlines compose like MMD: every material drawn later in the author's
   * order covers earlier hulls, and each hull sits over everything drawn before it.
   */
  drawMaterials(pass, inst, type) {
    let currentPipeline = null;
    let bound = false;
    for (const draw of inst.drawCalls) {
      if (draw.type !== type || !this.shouldRenderDrawCall(inst, draw))
        continue;
      if (!bound) {
        pass.setBindGroup(0, this.perFrameBindGroup);
        pass.setBindGroup(1, inst.mainPerInstanceBindGroup);
        bound = true;
      }
      const pipeline = this.pipelineForDrawCall(inst, draw);
      if (pipeline !== currentPipeline) {
        pass.setPipeline(pipeline);
        currentPipeline = pipeline;
      }
      pass.setBindGroup(2, draw.bindGroup);
      pass.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
      if (draw.outline && this.outlineEnabled) {
        pass.setPipeline(this.outlinePipeline);
        pass.setBindGroup(0, this.outlinePerFrameBindGroup);
        pass.setBindGroup(2, draw.outline.bindGroup);
        pass.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
        pass.setBindGroup(0, this.perFrameBindGroup);
        currentPipeline = null;
      }
    }
  }
  /**
   * Main-pass render sequence for one model instance — babylon-mmd parity:
   * opaque bucket, the hair-over-eyes stencil pass, then alpha-blend materials
   * in PMX author order with depth write ON (forceDepthWrite). Outlines are not
   * a separate phase: drawMaterials draws each edge-flagged material's hull
   * right after the material itself, like MMD's per-mesh outline stage.
   */
  setModelDrawState(pass, inst) {
    pass.setVertexBuffer(0, inst.vertexBuffer);
    pass.setVertexBuffer(1, inst.jointsBuffer);
    pass.setVertexBuffer(2, inst.weightsBuffer);
    pass.setIndexBuffer(inst.indexBuffer, "uint32");
    pass.setStencilReference(_Engine.STENCIL_EYE_VALUE);
  }
  renderModelOpaquePhase(pass, inst) {
    this.setModelDrawState(pass, inst);
    this.drawMaterials(pass, inst, "opaque");
    this.drawHairOverEyes(pass, inst);
  }
  renderModelTransparentPhase(pass, inst) {
    this.setModelDrawState(pass, inst);
    this.drawMaterials(pass, inst, "transparent");
  }
  /** Depth-only re-draw of transparent-bucket materials (see depth-prepass.ts).
   *  Dormant — kept for a future order-independent-transparency path. */
  // eslint-disable-next-line @typescript-eslint/no-unused-vars
  drawTransparentDepthPrepass(pass, inst) {
    let bound = false;
    for (const draw of inst.drawCalls) {
      if (draw.type !== "transparent" || !this.shouldRenderDrawCall(inst, draw))
        continue;
      if (!bound) {
        pass.setPipeline(this.transparentDepthPrepassPipeline);
        pass.setBindGroup(0, this.perFrameBindGroup);
        pass.setBindGroup(1, inst.mainPerInstanceBindGroup);
        bound = true;
      }
      pass.setBindGroup(2, draw.bindGroup);
      pass.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
    }
  }
  /**
   * Second hair pass for the see-through-hair effect. Re-draws every hair-class grouped
   * opaque draw with its compiled over-eyes pipeline — stencil-matched to `EYE_VALUE`,
   * `IS_OVER_EYES=true` (25% alpha), depth-write off. Ungrouped materials are neutral and
   * never participate.
   */
  drawHairOverEyes(pass, inst) {
    let bound = false;
    let currentPipeline = null;
    for (const draw of inst.drawCalls) {
      if (draw.type !== "opaque" || !this.shouldRenderDrawCall(inst, draw))
        continue;
      const overEyes = this.overEyesPipelineFor(inst, draw);
      if (!overEyes)
        continue;
      if (!bound) {
        pass.setBindGroup(0, this.perFrameBindGroup);
        pass.setBindGroup(1, inst.mainPerInstanceBindGroup);
        bound = true;
      }
      if (overEyes !== currentPipeline) {
        pass.setPipeline(overEyes);
        currentPipeline = overEyes;
      }
      pass.setBindGroup(2, draw.bindGroup);
      pass.drawIndexed(draw.count, 1, draw.firstIndex, 0, 0);
    }
  }
  // The over-eyes pipeline for a hair-class grouped draw call, or null. Ungrouped
  // materials are neutral — no see-through pass.
  overEyesPipelineFor(inst, dc) {
    if (!dc.groupId)
      return null;
    const install = inst.styleGroups.get(dc.groupId);
    return install?.renderClass === "hair" ? install.overEyesPipeline ?? null : null;
  }
  updateCameraUniforms() {
    const viewMatrix = this.camera.getViewMatrix();
    const projectionMatrix = this.camera.getProjectionMatrix();
    const cameraPos = this.camera.getEyePosition();
    this.cameraMatrixData.set(viewMatrix.values, 0);
    this.cameraMatrixData.set(projectionMatrix.values, 16);
    this.cameraMatrixData[32] = cameraPos.x;
    this.cameraMatrixData[33] = cameraPos.y;
    this.cameraMatrixData[34] = cameraPos.z;
    this.cameraMatrixData[35] = this.canvas.height;
    this.device.queue.writeBuffer(this.cameraUniformBuffer, 0, this.cameraMatrixData);
    if ((this.backdropEquirectView || this.backgroundEffect) && this.compositeUniformBuffer) {
      const v = viewMatrix.values;
      const u = this.compositeUniformData;
      const tanHalf = Math.tan((this.camera.fov ?? Math.PI / 4) / 2);
      const aspect = this.canvas.width / Math.max(1, this.canvas.height);
      u[12] = v[0];
      u[13] = v[4];
      u[14] = v[8];
      u[15] = tanHalf * aspect;
      u[16] = v[1];
      u[17] = v[5];
      u[18] = v[9];
      u[19] = tanHalf;
      u[20] = v[2];
      u[21] = v[6];
      u[22] = v[10];
      u[23] = 0;
      u[24] = (performance.now() - this.bgEffectEpochMs) / 1e3;
      u[26] = this.canvas.width;
      u[27] = this.canvas.height;
      this.device.queue.writeBuffer(this.compositeUniformBuffer, 0, u);
    }
  }
  updateSkinMatrices() {
    this.forEachInstance((inst) => {
      const skinMatrices = inst.model.getSkinMatrices();
      this.device.queue.writeBuffer(inst.skinMatrixBuffer, 0, skinMatrices.buffer, skinMatrices.byteOffset, skinMatrices.byteLength);
    });
  }
  // frameIntervalMs is the true vsync-to-vsync frame interval (render dt), NOT the CPU
  // time spent in render() — the latter misses GPU cost and pacing, so it can read fast
  // while the scene stutters. Metrics are derived from a ring buffer of these intervals.
  updateStats(frameIntervalMs) {
    const w = _Engine.STATS_WINDOW;
    this.frameIntervals[this.frameIntervalWrite] = frameIntervalMs;
    this.frameIntervalWrite = (this.frameIntervalWrite + 1) % w;
    if (this.frameIntervalFilled < w)
      this.frameIntervalFilled++;
    const now = performance.now();
    if (now - this.lastStatsCompute < _Engine.STATS_REFRESH_MS)
      return;
    this.lastStatsCompute = now;
    const n = this.frameIntervalFilled;
    if (n === 0)
      return;
    let sum = 0;
    let max = 0;
    for (let i = 0; i < n; i++) {
      const v = this.frameIntervals[i];
      sum += v;
      if (v > max)
        max = v;
    }
    const mean = sum / n;
    let varSum = 0;
    for (let i = 0; i < n; i++) {
      const d = this.frameIntervals[i] - mean;
      varSum += d * d;
    }
    const stddev = Math.sqrt(varSum / n);
    const sorted = this.frameIntervals.slice(0, n).sort();
    const p99 = sorted[Math.min(n - 1, Math.floor(n * 0.99))];
    this.stats.fps = mean > 0 ? Math.round(1e3 / mean) : 0;
    this.stats.frameTime = Math.round(mean * 100) / 100;
    this.stats.frameTimeMax = Math.round(max * 100) / 100;
    this.stats.fps1PercentLow = p99 > 0 ? Math.round(1e3 / p99) : 0;
    this.stats.jitter = Math.round(stddev * 100) / 100;
    this.stats.cpuAnimMs = Math.round(this.cpuAnimMs * 100) / 100;
    this.stats.cpuPhysicsMs = Math.round(this.cpuPhysicsMs * 100) / 100;
    this.stats.cpuRenderMs = Math.round(this.cpuRenderMs * 100) / 100;
  }
};
Engine.instance = null;
Engine.GIZMO_RING_SEGMENTS = 96;
Engine.GIZMO_RING_RADIUS = 0.8;
Engine.GIZMO_AXIS_LENGTH = 1.25;
Engine.GIZMO_WORLD_SIZE = 1.5;
Engine.GIZMO_THICKNESS_PX = 15;
Engine.GIZMO_PICK_THRESHOLD_PX = 17;
Engine.MULTISAMPLE_COUNT = 4;
Engine.STENCIL_EYE_VALUE = 1;
Engine.BLOOM_MASK_FORMAT = "rg8unorm";
Engine.BLOOM_MAX_LEVELS = 5;
Engine.FILMIC_LUT_WIDTH = 256;
Engine.SHADOW_MAP_SIZE = 4096;
Engine.STATS_WINDOW = 120;
Engine.STATS_REFRESH_MS = 500;

// node_modules/.pnpm/reze-engine@0.36.1/node_modules/reze-engine/dist/locomotion.js
var TWO_PI = Math.PI * 2;

// scripts/preview-render.ts
var injected = window.__MODEL_PATH__;
var params = new URLSearchParams(location.search);
var modelPath = injected ?? params.get("model") ?? (location.hash.length > 1 ? location.hash.slice(1) : "");
var W = 512;
var H = 640;
var canvas = document.createElement("canvas");
canvas.width = W;
canvas.height = H;
canvas.style.cssText = `position:fixed;inset:0;margin:auto;width:${W}px;height:${H}px;background:#1a1a22;`;
document.body.style.cssText = "margin:0;background:#0f0f13;";
document.body.appendChild(canvas);
var status = document.createElement("div");
status.style.cssText = "position:fixed;bottom:10px;left:0;right:0;text-align:center;color:#888;font:12px monospace;";
document.body.appendChild(status);
async function main() {
  if (!modelPath) {
    status.textContent = `modelPath empty. URL: ${location.href}`;
    return;
  }
  try {
    const engine = new Engine(canvas, {
      bloom: { color: new Vec3(0.5, 0.1, 0.9), intensity: 0.03 },
      camera: { distance: 30 }
    });
    await engine.init();
    engine.setIKEnabled(false);
    const model = await engine.loadModel("preview", modelPath);
    await engine.autoStyleGroups("preview");
    engine.setCameraFollow(model, "\u30BB\u30F3\u30BF\u30FC", new Vec3(0, 3, 0), 0.15);
    engine.runRenderLoop(() => {
      status.textContent = modelPath;
    });
  } catch (err2) {
    status.textContent = `ERR ${err2 instanceof Error ? err2.message : String(err2)}`;
    console.error(err2);
  }
}
main();
