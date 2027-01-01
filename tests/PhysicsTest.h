#pragma once

#ifdef _WIN32
#include <windows.h>
#endif
#include "CKAll.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void check(bool ok, const char *stage)
{
    if (!ok)
    {
        fprintf(stderr, "failed at %s\n", stage);
        exit(2);
    }
}
static CKBehavior *block(CKContext *ctx, CKBeObject *owner, CKGUID g)
{
    CKBehaviorPrototype *p = CKGetPrototypeFromGuid(g);
    check(p != NULL, "prototype");
    CKBehavior *b = static_cast<CKBehavior *>(ctx->CreateObject(CKCID_BEHAVIOR, p->GetName()));
    check(b && b->InitFromGuid(g) == CK_OK, "instantiate");
    for (int i = 0; i < p->GetInParameterCount(); ++i)
    {
        CKPARAMETER_DESC *d = p->GetInParameterList()[i];
        CKParameterLocal *s = ctx->CreateCKParameterLocal(d->Name, d->Guid);
        check(s && b->GetInputParameter(i)->SetDirectSource(s) == CK_OK, "bind");
        if (d->DefaultValueString)
            s->SetStringValue(d->DefaultValueString);
    }
    check(b->SetOwner(owner, FALSE) == CK_OK, "owner");
    return b;
}

static unsigned bits(float f)
{
    unsigned out;
    memcpy(&out, &f, 4);
    check((out & 0x7f800000u) != 0x7f800000u, "non-finite sample");
    return out;
}

static CK3dEntity *box(CKContext *ctx, char *name, float x, float y, float z)
{
    CK3dEntity *e = static_cast<CK3dEntity *>(ctx->CreateObject(CKCID_3DOBJECT, name));
    CKMesh *mesh = static_cast<CKMesh *>(ctx->CreateObject(CKCID_MESH, name));
    check(mesh && e && mesh->SetVertexCount(8), "mesh");
    for (int i = 0; i < 8; ++i)
    {
        VxVector v(i & 1 ? x : -x, i & 2 ? y : -y, i & 4 ? z : -z);
        mesh->SetVertexPosition(i, &v);
    }
    int faces[][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
                      {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {4, 6, 2}, {1, 3, 5}, {3, 7, 5}};
    mesh->SetFaceCount(12);
    for (int i = 0; i < 12; ++i)
        mesh->SetFaceVertexIndex(i, faces[i][0], faces[i][1], faces[i][2]);
    mesh->VertexMove();
    e->SetCurrentMesh(mesh);
    return e;
}
