/***************************************************************************
This file is part of the Apollo/Shuttle Flight Design System

Copyright (C) 2024 Niklas Beug

This program is free software: you can redistribute it and/or modify it under the terms of
the GNU General Public License as published by the Free Software Foundation, version 3.

This program is distributed in the hope that it will be useful, but WITHOUT ANY
WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A
PARTICULAR PURPOSE. See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with this
program. If not, see <https://www.gnu.org/licenses/>.

**************************************************************************/

#include "FDSOutputDialog.h"
#include <wx/stattext.h>
#include <wx/statline.h>
#include <fstream>

BEGIN_EVENT_TABLE(FDSOutputDialog, wxFrame)
//EVT_MOUSE_EVENTS(FDSOutputDialog::OnMouseEvent)
EVT_MENU(ID_DATA_SAVE, FDSOutputDialog::SaveData)
END_EVENT_TABLE()

FDSOutputDialog::FDSOutputDialog(const wxString& title, const std::vector<std::string>& data) :
    wxFrame(NULL, wxID_ANY, title, wxDefaultPosition, wxSize(768, 768), wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER),
    filename("Output.txt")
{

    wxString arr;

    for (unsigned i = 0; i < data.size(); i++)
    {
        arr.append(data[i]);
        arr.append("\n");
    }

    textField = new wxTextCtrl(this, wxID_ANY, arr, wxDefaultPosition, wxDefaultSize, wxTE_MULTILINE | wxTE_READONLY);
    textField->Bind(wxEVT_RIGHT_DOWN, &FDSOutputDialog::OnMouseEvent, this);

    wxFont font = textField->GetFont();

    font.SetFamily(wxFONTFAMILY_TELETYPE);

    textField->SetFont(font);
}

void FDSOutputDialog::OnMouseEvent(wxMouseEvent& event)
{
    if (event.RightDown())
    {
        wxMenu menu;

        menu.Append(ID_DATA_SAVE, "Export Data...");

        PopupMenu(&menu);
    }
}

void FDSOutputDialog::SaveData(wxCommandEvent& event)
{
    wxFileDialog dlg(this, "Select save file name", "", "Output.txt", "*.*",
        wxFD_SAVE | wxFD_OVERWRITE_PROMPT);

    if (dlg.ShowModal() == wxID_OK)
    {
        std::string filename;
        filename = dlg.GetPath().c_str();

        DumpData(filename);
    }
}

void FDSOutputDialog::DumpData(const std::string& fn)
{
    std::ofstream outfile;
    std::string outname = filename;
    if (fn != "")
        outname = fn;

    if (outname != "")
    {
        outfile.open(outname.c_str());

        for (int i = 0; i < textField->GetNumberOfLines(); i++)
        {
            outfile << textField->GetLineText(i) << std::endl;
        }
        outfile.close();
    }
}