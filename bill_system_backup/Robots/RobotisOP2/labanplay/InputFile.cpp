#include "InputFile.h"
#include <ctype.h>



CInputFile::CInputFile(void)
    :   m_iChPushedBack(-1)
    ,   m_pfile(NULL)
{ }



CInputFile::~CInputFile()
{
    Close();
}



void CInputFile::Close(void)
{
    if (m_pfile != NULL)
        {
        fclose(m_pfile);
        m_pfile = NULL;
        }
}



int CInputFile::GetCh(void)
{
    char ch;


    if (m_iChPushedBack >= 0)
        {
        ch = (char)m_iChPushedBack;
        m_iChPushedBack = -1;
        }
    else
        {
        size_t cch = fread(&ch, 1, 1, m_pfile);


        if (cch < 1)
            return (-1);
        }

    return (ch);
}



int CInputFile::GetChNS(void)
{
    for (;;)
        {
        int iCh = GetCh();


        if (iCh < 1)
            return (iCh);
        if (!isspace((char)iCh))
            return (iCh);
        }
}



int CInputFile::GetInt(void)
{
    int i = 0;
    int iCh = GetChNS();


    for (;;)
        {
        if (iCh < 0)
            break;
        if (!isdigit((char)iCh))
            {
            PushBack(iCh);
            break;
            }

        i = i * 10 + (iCh - '0');
        iCh = GetCh();
        }

    return (i);
}



void CInputFile::PushBack(int iCh)
{
    m_iChPushedBack = iCh;
}



int CInputFile::SkipToEOL(void)
{
    int iCh;


    do
        {
        iCh = GetCh();
        } while ((iCh >= 0) && (iCh != '\n'));

    return (iCh);
}



bool CInputFile::Open(const char *szPathInput)
{
    Close();

    printf("Opening file %s\n", szPathInput);
    m_pfile = fopen(szPathInput, "r");
    return (m_pfile != NULL);
}

