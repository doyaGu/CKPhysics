#ifndef PHYSICS_CONVERT_H
#define PHYSICS_CONVERT_H

#include "CKPhysicsManager.h"
#include "VxScalar.h"
#include <math.h>
#include <string.h>

inline IVP_U_Point PhysicsPoint(VxVector v)
{
    return IVP_U_Point(v.x, v.y, v.z);
}
template <class T> inline VxVector PhysicsVector(const T &p)
{
    return VxVector(float(p.k[0]), float(p.k[1]), float(p.k[2]));
}
inline VxVector PhysicsScale(CK3dEntity *entity)
{
    const VxMatrix &m = entity->GetLocalMatrix();
    const VxScalarContext math;
    VxVector scale;
    for (int i = 0; i < 3; i++)
    {
        const VxScalar x = math.Load(m[i][0]), y = math.Load(m[i][1]), z = math.Load(m[i][2]);
        scale[i] = (x * x + y * y + z * z).SquareRoot().ToFloat();
    }
    return scale;
}

// Virtools 2.1 uses the SSE reciprocal square root estimate without refinement.
inline float PhysicsInverseLength(float square)
{
    unsigned bits;
    memcpy(&bits, &square, 4);
    unsigned exponent = (bits >> 23) & 255;
    if (!exponent)
        bits = 0x7f800000;
    else if (exponent == 255)
        bits = (bits & 0x7fffff) ? bits | 0x400000 : 0;
    else
    {
        unsigned fraction = (bits >> 13) & 1023;
        unsigned midpoint = (2049 + 2 * fraction) << ((exponent + 1) & 1);
        unsigned estimate = (unsigned)sqrt(137438953472.0 / midpoint);
        double half = estimate + .5;
        if (half * half * midpoint < 137438953472.0)
            ++estimate;
        bits = ((380 - exponent) / 2 << 23) | ((estimate - 4096) << 11);
    }
    float value;
    memcpy(&value, &bits, 4);
    return value;
}

inline void PhysicsNormalize(VxVector &axis)
{
    const VxScalarContext math;
    float x = axis.x, y = axis.y, z = axis.z;
    float xx = (math.Load(x) * x).ToFloat();
    float yy = (math.Load(y) * y).ToFloat();
    float zz = (math.Load(z) * z).ToFloat();
    float zx = (math.Load(zz) + xx).ToFloat();
    float inverse = PhysicsInverseLength((math.Load(zx) + yy).ToFloat());
    for (int j = 0; j < 3; ++j)
        axis[j] = (math.Load(axis[j]) * inverse).ToFloat();
}

inline void PhysicsNormalizeRotation(VxMatrix &m)
{
    const VxScalarContext math;
    for (int i = 0; i < 2; ++i)
    {
        VxVector axis(m[i][0], m[i][1], m[i][2]);
        PhysicsNormalize(axis);
        for (int j = 0; j < 3; ++j)
            m[i][j] = axis[j];
    }
    for (int i = 0; i < 3; ++i)
    {
        int j = (i + 1) % 3, k = (i + 2) % 3;
        m[2][i] = (math.Load(m[0][j]) * m[1][k] - math.Load(m[0][k]) * m[1][j]).ToFloat();
    }
}

inline IVP_U_Quat PhysicsOrientation(VxMatrix mat)
{
    XSwap(mat[0][1], mat[1][0]);
    XSwap(mat[0][2], mat[2][0]);
    XSwap(mat[1][2], mat[2][1]);

    VxQuaternion q;
    PhysicsNormalizeRotation(mat);
    q.FromMatrix(mat, TRUE, TRUE);
    IVP_U_Quat r;
    r.x = q.x;
    r.y = q.y;
    r.z = q.z;
    r.w = q.w;
    return r;
}

inline IVP_U_Quat PhysicsOrientation(CK3dEntity *e)
{
    VxQuaternion q;
    e->GetQuaternion(&q);
    IVP_U_Quat r;
    r.x = q.x;
    r.y = q.y;
    r.z = q.z;
    r.w = q.w;
    return r;
}

inline VxVector PhysicsPosition(CK3dEntity *e)
{
    VxVector pos;
    e->GetPosition(&pos);
    return pos;
}

#endif
