#pragma once
#include <stdio.h>



class CInputFile
{
public:
    CInputFile(void);
    ~CInputFile();

    void Close(void);
    int GetCh(void);
    int GetChNS(void);
    int GetInt(void);
    bool Open(const char *szPathInput);
    void PushBack(int iCh);
    int SkipToEOL(void);


protected:
    int m_iChPushedBack; //If not -1, last character that was pushed back
    FILE *m_pfile; //File being read
}; //class CInputFile
