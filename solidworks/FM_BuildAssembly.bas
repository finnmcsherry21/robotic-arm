Attribute VB_Name = "FM_BuildAssembly"
' =====================================================================================
' FM-6 desktop arm - build the SolidWorks 2026 parts and assembly from the STEP files.
'
' What it does (each step writes a line to solidworks\FM_build_log.txt):
'   1. Opens every part STEP in step\parts\, adds the FM_AXIS_* reference axes listed in
'      axis_features.csv, and saves it as solidworks\parts\FM_<part>.SLDPRT
'   2. Makes a new assembly, inserts every instance from placement_table.csv at its exact
'      zero-pose position (arm straight up), and fixes the base parts
'   3. Adds the mates from mate_table.csv: joint axes, axial positions, limit angles,
'      gripper slides + 5..45 mm limits, and lock mates for parts that ride on a link
'   4. Saves solidworks\FM_arm.SLDASM and runs Pack and Go into solidworks\FM_arm_PackAndGo\
'
' How to run: see SOLIDWORKS_INSTRUCTIONS.md. Written against the documented SOLIDWORKS API
' (LoadFile4, AddComponent5, Transform2, AddMate5, GetPackAndGo). It has NOT been run on a real
' SOLIDWORKS install yet; if any step fails, the log says which, and MANUAL_MATE_TABLE.md has
' the same data to finish by hand.
' =====================================================================================
Option Explicit

Const swDocPART As Long = 1
Const swDocASSEMBLY As Long = 2
Const swSaveAsCurrentVersion As Long = 0
Const swSaveAsOptions_Silent As Long = 1
Const swDefaultTemplateAssembly As Long = 9
Const swMateCOINCIDENT As Long = 0
Const swMateDISTANCE As Long = 5
Const swMateANGLE As Long = 6
Const swMateSYMMETRIC As Long = 8
Const swMateLOCK As Long = 16
Const swMateAlignALIGNED As Long = 0
Const swMateAlignANTI_ALIGNED As Long = 1
Const swMateAlignCLOSEST As Long = 2
Const swAddComponentConfigOptions_CurrentSelectedConfig As Long = 0
Const DEG As Double = 0.0174532925199433
Const MM As Double = 0.001

Dim swApp As Object
Dim ROOT As String, SWDIR As String, LOGF As Integer
Dim nErr As Long
Dim CN As Object      ' instance name -> component name SOLIDWORKS actually uses

Sub main()
    Set swApp = Application.SldWorks
    SWDIR = FolderOf(swApp.GetCurrentMacroPathName)
    ROOT = FolderOf(Left(SWDIR, Len(SWDIR) - 1))
    If Dir(SWDIR & "parts", vbDirectory) = "" Then MkDir SWDIR & "parts"
    LOGF = FreeFile
    Open SWDIR & "FM_build_log.txt" For Output As #LOGF
    Lg "FM-6 build started " & Now & "  root=" & ROOT

    ImportParts
    Dim assy As Object
    Set assy = BuildAssembly()
    If Not assy Is Nothing Then
        AddMates assy
        Dim e As Long, w As Long
        assy.ForceRebuild3 False
        assy.Extension.SaveAs SWDIR & "FM_arm.SLDASM", swSaveAsCurrentVersion, swSaveAsOptions_Silent, Nothing, e, w
        Lg "saved FM_arm.SLDASM (errors " & e & ", warnings " & w & ")"
        PackAndGo assy
    End If
    Lg "finished with " & nErr & " problem(s)"
    Close #LOGF
    MsgBox "FM-6 build finished with " & nErr & " problem(s)." & vbCrLf & "See " & SWDIR & "FM_build_log.txt", vbInformation
End Sub

' ---------------------------------------------------------------- step 1: parts
Sub ImportParts()
    Dim rows As Collection, r As Variant, axes As Collection, a As Variant
    Set rows = ReadCsv(SWDIR & "placement_table.csv")
    Set axes = ReadCsv(SWDIR & "axis_features.csv")
    Dim done As Object: Set done = CreateObject("Scripting.Dictionary")
    For Each r In rows
        Dim pf As String: pf = r(1)
        If Not done.Exists(pf) Then
            done.Add pf, True
            Dim outp As String: outp = SWDIR & "parts\" & pf & ".SLDPRT"
            If Dir(outp) <> "" Then
                Lg "part exists, kept: " & pf
            Else
                Dim stp As String: stp = ROOT & "step\parts\" & pf & ".step"
                Dim imp As Object, er As Long, doc As Object
                Set imp = swApp.GetImportFileData(stp)
                Set doc = swApp.LoadFile4(stp, "r", imp, er)
                If doc Is Nothing Then
                    Bad "could not import " & stp & " (error " & er & ")"
                Else
                    For Each a In axes
                        If a(0) = pf Then AddAxis doc, CStr(a(1)), CStr(a(2)), CStr(a(3))
                    Next
                    Dim e As Long, w As Long
                    doc.Extension.SaveAs outp, swSaveAsCurrentVersion, swSaveAsOptions_Silent, Nothing, e, w
                    Lg "saved " & pf & ".SLDPRT (errors " & e & ")"
                    swApp.CloseDoc doc.GetTitle
                End If
            End If
        End If
    Next
End Sub

Sub AddAxis(doc As Object, nm As String, p1 As String, p2 As String)
    doc.ClearSelection2 True
    Dim ok1 As Boolean, ok2 As Boolean
    ok1 = doc.Extension.SelectByID2(p1, "PLANE", 0, 0, 0, False, 0, Nothing, 0)
    ok2 = doc.Extension.SelectByID2(p2, "PLANE", 0, 0, 0, True, 0, Nothing, 0)
    If Not (ok1 And ok2) Then Bad "plane select failed for axis " & nm & " in " & doc.GetTitle: Exit Sub
    If doc.InsertAxis2(True) Then
        Dim f As Object: Set f = doc.FeatureByPositionReverse(0)
        f.Name = nm
        Lg "  axis " & nm & " added"
    Else
        Bad "InsertAxis2 failed for " & nm & " in " & doc.GetTitle
    End If
    doc.ClearSelection2 True
End Sub

' ---------------------------------------------------------------- step 2: assembly
Function BuildAssembly() As Object
    Dim tpl As String: tpl = swApp.GetUserPreferenceStringValue(swDefaultTemplateAssembly)
    Dim assy As Object: Set assy = swApp.NewDocument(tpl, 0, 0, 0)
    If assy Is Nothing Then Bad "no assembly template (" & tpl & ")": Exit Function
    Dim e As Long, w As Long
    assy.Extension.SaveAs SWDIR & "FM_arm.SLDASM", swSaveAsCurrentVersion, swSaveAsOptions_Silent, Nothing, e, w
    Dim mu As Object: Set mu = swApp.GetMathUtility
    Dim rows As Collection, r As Variant
    Set rows = ReadCsv(SWDIR & "placement_table.csv")
    Dim fixedSet As Object: Set fixedSet = CreateObject("Scripting.Dictionary")
    Dim fr As Variant
    For Each fr In ReadCsv(SWDIR & "fixed_components.csv"): fixedSet(fr(0)) = True: Next
    Dim comps As Object: Set comps = CreateObject("Scripting.Dictionary")
    Set CN = CreateObject("Scripting.Dictionary")
    For Each r In rows
        Dim inst As String: inst = r(0)
        Dim pth As String: pth = SWDIR & "parts\" & r(1) & ".SLDPRT"
        swApp.OpenDoc6 pth, swDocPART, 1, "", e, w     ' AddComponent needs the part loaded
        Dim c As Object
        Set c = assy.AddComponent5(pth, swAddComponentConfigOptions_CurrentSelectedConfig, "", False, "", 0, 0, 0)
        If c Is Nothing Then
            Bad "AddComponent5 failed: " & inst
        Else
            SetPose mu, c, r
            On Error Resume Next
            c.Name2 = inst            ' needs "allow component renaming"; if refused, the default name is used
            On Error GoTo 0
            comps.Add inst, c
            CN(inst) = c.Name2
        End If
    Next
    ' fix the base parts
    Dim k As Variant
    For Each k In fixedSet.Keys
        If comps.Exists(k) Then
            assy.ClearSelection2 True
            comps(k).Select4 False, Nothing, False
            assy.FixComponent
        End If
    Next
    Lg "inserted " & comps.Count & " components, fixed " & fixedSet.Count
    Set BuildAssembly = assy
End Function

' Our 4x4 is column-vector (p_world = R * p_local + t). SOLIDWORKS stores the rotation for
' row vectors, i.e. the transpose. The pose is read back and checked; if the check fails the
' other ordering is tried, so a wrong guess about the convention cannot go unnoticed.
Sub SetPose(mu As Object, c As Object, r As Variant)
    Dim m(11) As Double, i As Long
    For i = 0 To 11: m(i) = CDbl(r(3 + i)): Next
    Dim attempt As Long
    For attempt = 0 To 1
        Dim d(15) As Double
        If attempt = 0 Then
            d(0) = m(0): d(1) = m(4): d(2) = m(8): d(3) = m(1): d(4) = m(5): d(5) = m(9): d(6) = m(2): d(7) = m(6): d(8) = m(10)
        Else
            d(0) = m(0): d(1) = m(1): d(2) = m(2): d(3) = m(4): d(4) = m(5): d(5) = m(6): d(6) = m(8): d(7) = m(9): d(8) = m(10)
        End If
        d(9) = m(3) * MM: d(10) = m(7) * MM: d(11) = m(11) * MM: d(12) = 1
        Dim t As Object: Set t = mu.CreateTransform(d)
        c.Transform2 = t
        ' check: local point (0.01, 0.02, 0.03) m must land where our matrix says
        Dim p(2) As Double: p(0) = 0.01: p(1) = 0.02: p(2) = 0.03
        Dim mp As Object: Set mp = mu.CreatePoint(p)
        Set mp = mp.MultiplyTransform(c.Transform2)
        Dim q As Variant: q = mp.ArrayData
        Dim ex(2) As Double
        ex(0) = m(0) * 0.01 + m(1) * 0.02 + m(2) * 0.03 + m(3) * MM
        ex(1) = m(4) * 0.01 + m(5) * 0.02 + m(6) * 0.03 + m(7) * MM
        ex(2) = m(8) * 0.01 + m(9) * 0.02 + m(10) * 0.03 + m(11) * MM
        If Abs(q(0) - ex(0)) + Abs(q(1) - ex(1)) + Abs(q(2) - ex(2)) < 0.000001 Then Exit Sub
    Next
    Bad "pose check failed for " & r(0)
End Sub

' ---------------------------------------------------------------- step 3: mates
Sub AddMates(assy As Object)
    Dim rows As Collection, r As Variant, nm As String
    Set rows = ReadCsv(SWDIR & "mate_table.csv")
    nm = assy.GetTitle
    If InStr(nm, ".") > 0 Then nm = Left(nm, InStr(nm, ".") - 1)
    Dim ok As Long
    For Each r In rows
        Dim typ As String: typ = r(1)
        Dim al As Long
        Select Case r(6)
            Case "aligned": al = swMateAlignALIGNED
            Case "anti-aligned": al = swMateAlignANTI_ALIGNED
            Case Else: al = swMateAlignCLOSEST
        End Select
        assy.ClearSelection2 True
        Dim s1 As Boolean, s2 As Boolean, s3 As Boolean
        s1 = SelectEnt(assy, nm, CStr(r(2)), CStr(r(3)), False, 1)
        s2 = SelectEnt(assy, nm, CStr(r(4)), CStr(r(5)), True, 1)
        s3 = True
        If typ = "symmetric" Then s3 = SelectEnt(assy, nm, "j6_carrier", "Top Plane", True, 2)
        If Not (s1 And s2 And s3) Then
            Bad "mate " & r(0) & " (" & typ & "): could not select " & r(2) & "/" & r(3) & " + " & r(4) & "/" & r(5)
        Else
            Dim er As Long, mt As Object
            Select Case typ
                Case "coincident_axis", "coincident"
                    Set mt = assy.AddMate5(swMateCOINCIDENT, al, False, 0, 0, 0, 0, 0, 0, 0, 0, False, False, 0, er)
                Case "distance"
                    Set mt = assy.AddMate5(swMateDISTANCE, al, False, CDbl(r(7)) * MM, 0, 0, 0, 0, 0, 0, 0, False, False, 0, er)
                Case "limit_angle"
                    Set mt = assy.AddMate5(swMateANGLE, al, False, 0, 0, 0, 0, 0, CDbl(r(7)) * DEG, CDbl(r(9)) * DEG, CDbl(r(8)) * DEG, False, False, 0, er)
                Case "limit_distance"
                    Set mt = assy.AddMate5(swMateDISTANCE, al, False, CDbl(r(7)) * MM, CDbl(r(9)) * MM, CDbl(r(8)) * MM, 0, 0, 0, 0, 0, False, False, 0, er)
                Case "symmetric"
                    Set mt = assy.AddMate5(swMateSYMMETRIC, al, False, 0, 0, 0, 0, 0, 0, 0, 0, False, False, 0, er)
                Case "lock"
                    Set mt = assy.AddMate5(swMateLOCK, al, False, 0, 0, 0, 0, 0, 0, 0, 0, False, False, 0, er)
            End Select
            If mt Is Nothing Then
                Bad "mate " & r(0) & " (" & typ & ") failed, error " & er & " - " & r(10)
            Else
                ok = ok + 1
            End If
        End If
    Next
    assy.ClearSelection2 True
    Lg "mates added: " & ok & " of " & rows.Count
End Sub

Function SelectEnt(assy As Object, asmName As String, comp As String, ent As String, app As Boolean, mark As Long) As Boolean
    If Not CN.Exists(comp) Then SelectEnt = False: Exit Function
    Dim cn_ As String: cn_ = CN(comp)
    If ent = "COMPONENT" Then
        SelectEnt = assy.Extension.SelectByID2(cn_ & "@" & asmName, "COMPONENT", 0, 0, 0, app, mark, Nothing, 0)
    Else
        Dim kind As String: kind = "PLANE"
        If Left(ent, 7) = "FM_AXIS" Then kind = "AXIS"
        SelectEnt = assy.Extension.SelectByID2(ent & "@" & cn_ & "@" & asmName, kind, 0, 0, 0, app, mark, Nothing, 0)
    End If
End Function

' ---------------------------------------------------------------- step 4: Pack and Go
Sub PackAndGo(assy As Object)
    Dim pg As Object: Set pg = assy.Extension.GetPackAndGo
    If pg Is Nothing Then Bad "GetPackAndGo returned nothing": Exit Sub
    Dim dest As String: dest = SWDIR & "FM_arm_PackAndGo"
    If Dir(dest, vbDirectory) = "" Then MkDir dest
    pg.IncludeDrawings = False
    pg.IncludeSimulationResults = False
    pg.FlattenToSingleFolder = True
    pg.SetSaveToName True, dest
    Dim st As Variant: st = assy.Extension.SavePackAndGo(pg)
    Lg "Pack and Go written to " & dest
End Sub

' ---------------------------------------------------------------- helpers
Function ReadCsv(path As String) As Collection
    Dim col As New Collection, f As Integer, ln As String, first As Boolean
    f = FreeFile: first = True
    Open path For Input As #f
    Do While Not EOF(f)
        Line Input #f, ln
        If Not first And Len(Trim(ln)) > 0 Then col.Add SplitCsv(ln)
        first = False
    Loop
    Close #f
    Set ReadCsv = col
End Function

Function SplitCsv(ln As String) As Variant
    Dim out() As String, n As Long, i As Long, q As Boolean, cur As String, ch As String
    ReDim out(0)
    For i = 1 To Len(ln)
        ch = Mid(ln, i, 1)
        If ch = """" Then
            q = Not q
        ElseIf ch = "," And Not q Then
            out(n) = cur: cur = "": n = n + 1: ReDim Preserve out(n)
        Else
            cur = cur & ch
        End If
    Next
    out(n) = cur
    SplitCsv = out
End Function

Function FolderOf(p As String) As String
    FolderOf = Left(p, InStrRev(p, "\"))
End Function

Sub Lg(s As String)
    Print #LOGF, s
End Sub

Sub Bad(s As String)
    nErr = nErr + 1
    Print #LOGF, "PROBLEM: " & s
End Sub
