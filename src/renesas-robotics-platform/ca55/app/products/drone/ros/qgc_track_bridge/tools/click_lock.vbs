' click_lock.vbs — silent launcher for qgc_click_lock.py
' Double-click this file. No console window will appear.
' Edit BOARD_HOST below if your board is on a different address.

' Const BOARD_HOST = "192.168.1.61"
Const BOARD_HOST = "192.168.0.141"
Const BOARD_PORT = "14560"
Const ALPHA      = "0.3"

Set oShell = CreateObject("WScript.Shell")
Set oFSO   = CreateObject("Scripting.FileSystemObject")
sDir = oFSO.GetParentFolderName(WScript.ScriptFullName)
sPy  = sDir & "\qgc_click_lock.py"

' Install pymavlink silently if missing (shows a brief console only once)
If oShell.Run("python -c ""import pymavlink""", 0, True) <> 0 Then
    oShell.Run "cmd /c python -m pip install pymavlink & pause", 1, True
End If

' Launch with no console window (window style 0 = hidden, False = don't wait)
Dim sCmd
sCmd = "python """ & sPy & """ --host " & BOARD_HOST _
     & " --port " & BOARD_PORT _
     & " --alpha " & ALPHA _
     & " --fullscreen"
oShell.Run sCmd, 0, False
