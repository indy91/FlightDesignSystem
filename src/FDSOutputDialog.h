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

#pragma once

#include <wx/wx.h>
#include <string>
#include <vector>

class FDSOutputDialog : public wxFrame
{
public:
    FDSOutputDialog(const wxString& title, const std::vector<std::string>& data);

    void OnMouseEvent(wxMouseEvent& event);
    void SaveData(wxCommandEvent& event);
private:

    void DumpData(const std::string& fn);

    wxTextCtrl* textField;

    std::string filename;

    enum FDSOutputDialogEvents
    {
        ID_DATA_SAVE
    };

    DECLARE_EVENT_TABLE()
};