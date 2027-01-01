#include <windows.h>
#include <stdio.h>
#include <string.h>
#include "CKAll.h"
static const char *val(const char *s)
{
    return s ? s : "";
}
static void params(char tag, CKPARAMETER_DESC **list, int count)
{
    for (int i = 0; i < count; i++)
    {
        CKPARAMETER_DESC *p = list[i];
        printf("%c\t%s\t%08X-%08X\t%d\t%s\t", tag, val(p->Name), p->Guid.d1, p->Guid.d2, p->Type,
               val(p->DefaultValueString));
        if (p->DefaultValue)
            for (int j = 0; j < p->DefaultValueSize; j++)
                printf("%02x", p->DefaultValue[j]);
        puts("");
    }
}
int main(int argc, char **argv)
{
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
    setvbuf(stdout, NULL, _IONBF, 0);
    if (argc != 2 || CKStartUp() != CK_OK)
        return 1;
    int before = CKGetPrototypeDeclarationCount();
    if (CKGetPluginManager()->RegisterPlugin(argv[1]) != CK_OK)
        return 2;
    int count = CKGetPrototypeDeclarationCount();
    fprintf(stderr, "declared %d -> %d\n", before, count);
    for (int i = 0; i < count; i++)
    {
        CKObjectDeclaration *d = CKGetPrototypeDeclaration(i);
        if (!d || !d->GetCreationFunction())
            continue;
        CKGUID g = d->GetGuid();
        CKBehaviorPrototype *p = CKGetPrototypeFromGuid(g);
        if (!p)
            return 3;
        printf("B\t%s\t%08X-%08X\t%d\t%d\t%s\t%s\t%s\t%d\t%d\t%d\t%d\t%s\n", val(d->GetName()), g.d1, g.d2,
               d->GetVersion(), d->GetCompatibleClassId(), val(d->GetCategory()), val(d->GetDescription()),
               val(p->GetName()), (int)p->GetFlags(), (int)p->GetBehaviorFlags(), p->GetApplyToClassID(),
               p->GetBehaviorCallbackFct() != NULL, val(d->GetAuthorName()));
        for (int j = 0; j < d->GetManagerNeededCount(); j++)
        {
            CKGUID m = d->GetManagerNeeded(j);
            printf("M\t%08X-%08X\n", m.d1, m.d2);
        }
        for (int j = 0; j < p->GetInputCount(); j++)
            printf("I\t%s\n", p->GetInIOList()[j]->Name);
        for (int j = 0; j < p->GetOutputCount(); j++)
            printf("O\t%s\n", p->GetOutIOList()[j]->Name);
        params('i', p->GetInParameterList(), p->GetInParameterCount());
        params('o', p->GetOutParameterList(), p->GetOutParameterCount());
        params('l', p->GetLocalParameterList(), p->GetLocalParameterCount());
    }
    CKShutdown();
    return count > before ? 0 : 4;
}
