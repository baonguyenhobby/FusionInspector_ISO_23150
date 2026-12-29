#include "Fusion3DScene.h"
#include "FusionDataset.h"
#include "Scene3DData.h"
#include "FusionInspector.h"
#include "Components/LineBatchComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"

namespace
{
	int32 FindColumnId(const TArray<FIsoColumn>& Cols, const TCHAR* Id)
	{
		for (int32 i = 0; i < Cols.Num(); ++i) { if (Cols[i].Id == Id) return i; }
		return INDEX_NONE;
	}
	int32 FindColumnName(const TArray<FIsoColumn>& Cols, const TCHAR* Name)
	{
		for (int32 i = 0; i < Cols.Num(); ++i) { if (Cols[i].Name.Contains(Name)) return i; }
		return INDEX_NONE;
	}
	/** Numeric cell; false for "None", "-", text. */
	bool CellNum(const TArray<FString>& Row, int32 Col, float& Out)
	{
		if (!Row.IsValidIndex(Col) || Row[Col].IsEmpty() || !Row[Col].IsNumeric()) return false;
		Out = FCString::Atof(*Row[Col]);
		return true;
	}
	float CellOr(const TArray<FString>& Row, int32 Col, float Default)
	{
		float V = Default;
		return CellNum(Row, Col, V) ? V : Default;
	}

	/** Same class colours as the BEV video legend. */
	FLinearColor ClassColor(const FString& Class)
	{
		if (Class.Contains(TEXT("Truck")))      return FLinearColor(1.f, 0.42f, 0.1f);
		if (Class.Contains(TEXT("Bus")))        return FLinearColor(1.f, 0.2f, 0.2f);
		if (Class.Contains(TEXT("Car")))        return FLinearColor(1.f, 0.66f, 0.05f);
		if (Class.Contains(TEXT("Pedestrian"))) return FLinearColor(0.3f, 0.7f, 1.f);
		if (Class.Contains(TEXT("Bicycle")) || Class.Contains(TEXT("Motor"))) return FLinearColor(0.78f, 0.45f, 1.f);
		return FLinearColor(0.9f, 0.9f, 0.9f);
	}
	FString ShortClass(const FString& Class)
	{
		FString S = Class;
		S.RemoveFromStart(TEXT("PMOCT_"));
		return S;
	}

	/** Blue -> cyan -> green -> yellow -> red for 0..1. */
	FLinearColor Ramp(float T)
	{
		T = FMath::Clamp(T, 0.f, 1.f);
		static const FLinearColor Stops[5] = { FLinearColor(0.15f, 0.25f, 1.f), FLinearColor(0.f, 0.85f, 1.f),
			FLinearColor(0.2f, 1.f, 0.3f), FLinearColor(1.f, 0.9f, 0.1f), FLinearColor(1.f, 0.25f, 0.1f) };
		const float X = T * 4.f;
		const int32 I = FMath::Min(3, (int32)X);
		return FMath::Lerp(Stops[I], Stops[I + 1], X - I);
	}

	/** Radial velocity over ground [m/s]: grey = static, blue = approaching, red = receding. */
	FLinearColor DopplerColor(float V)
	{
		if (FMath::Abs(V) < 0.5f) return FLinearColor(0.55f, 0.55f, 0.6f);
		const float A = FMath::Clamp(FMath::Abs(V) / 10.f, 0.25f, 1.f);
		return V < 0.f ? FMath::Lerp(FLinearColor(0.4f, 0.5f, 0.8f), FLinearColor(0.1f, 0.45f, 1.f), A)
		               : FMath::Lerp(FLinearColor(0.8f, 0.5f, 0.45f), FLinearColor(1.f, 0.2f, 0.1f), A);
	}

	FVector RotZ(const FVector& P, float Yaw)
	{
		const float C = FMath::Cos(Yaw), S = FMath::Sin(Yaw);
		return FVector(C * P.X - S * P.Y, S * P.X + C * P.Y, P.Z);
	}
}

AFusion3DScene::AFusion3DScene()
{
	PrimaryActorTick.bCanEverTick = false;

	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	RootComponent = Root;

	Lines = CreateDefaultSubobject<ULineBatchComponent>(TEXT("Lines"));
	Lines->SetupAttachment(Root);

	CaptureComponent = CreateDefaultSubobject<USceneCaptureComponent2D>(TEXT("Capture"));
	CaptureComponent->SetupAttachment(Root);
	CaptureComponent->bCaptureEveryFrame = false;      // SFusion3DView captures while it is visible
	CaptureComponent->bCaptureOnMovement = false;
	CaptureComponent->CaptureSource = ESceneCaptureSource::SCS_FinalColorLDR;
	CaptureComponent->PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
	CaptureComponent->FOVAngle = FovDeg;
	CaptureComponent->ShowFlags.SetEyeAdaptation(false);
	CaptureComponent->ShowFlags.SetBloom(false);
	CaptureComponent->ShowFlags.SetMotionBlur(false);
	CaptureComponent->ShowFlags.SetLensFlares(false);
	CaptureComponent->ShowFlags.SetFog(false);
	CaptureComponent->ShowFlags.SetAtmosphere(false);
}

void AFusion3DScene::SetData(TSharedPtr<const FFusionDataset> InData, TSharedPtr<const FScene3DData> InScene)
{
	Data = InData;
	Scene = InScene;
	CaptureComponent->ShowOnlyActors.Reset();
	CaptureComponent->ShowOnlyActors.Add(this);

	RowsByCycle.Reset();
	Geom.Reset();
	if (!Data.IsValid()) return;
	RowsByCycle.SetNum(Data->Tables.Num());
	Geom.SetNum(Data->Tables.Num());
	for (int32 t = 0; t < Data->Tables.Num(); ++t)
	{
		const FDetectionTable& T = Data->Tables[t];
		for (int32 r = 0; r < T.Rows.Num(); ++r)
		{
			RowsByCycle[t].FindOrAdd(T.Cycle.IsValidIndex(r) ? T.Cycle[r] : 0).Add(r);
		}
		// Decide from the ISO signal IDs how the table is drawn.
		FScene3DTableGeom& G = Geom[t];
		const TArray<FIsoColumn>& C = T.Columns;
		G.Sensor = FindColumnId(C, TEXT("A.1.4"));
		const int32 Bx = FindColumnId(C, TEXT("A.2.15[0]")), By = FindColumnId(C, TEXT("A.2.15[1]"));
		const int32 Bl = FindColumnId(C, TEXT("A.2.20[0]")), Bw = FindColumnId(C, TEXT("A.2.20[1]"));
		const int32 Vx = FindColumnName(C, TEXT("x vehicle")), Vy = FindColumnName(C, TEXT("y vehicle"));
		const int32 Rr = FindColumnId(C, TEXT("A.4.17[0]")), Ra = FindColumnId(C, TEXT("A.4.17[1]"));
		if (Bx != INDEX_NONE && By != INDEX_NONE && Bl != INDEX_NONE && Bw != INDEX_NONE)
		{
			G.Draw = EScene3DTableDraw::Boxes;
			G.X = Bx; G.Y = By; G.L = Bl; G.W = Bw;
			G.Z = FindColumnId(C, TEXT("A.2.15[2]"));
			G.H = FindColumnId(C, TEXT("A.2.20[2]"));
			G.Yaw = FindColumnId(C, TEXT("A.2.17[0]"));
		}
		else if (Vx != INDEX_NONE && Vy != INDEX_NONE)
		{
			G.Draw = EScene3DTableDraw::Points;
			G.X = Vx; G.Y = Vy;
			G.Doppler = FindColumnName(C, TEXT("velocity over ground"));
			if (G.Doppler == INDEX_NONE) { G.Doppler = FindColumnId(C, TEXT("A.4.19")); }
			G.Range = Rr; G.Elevation = FindColumnId(C, TEXT("A.4.17[2]"));
		}
		else if (Rr != INDEX_NONE && Ra != INDEX_NONE && G.Sensor != INDEX_NONE && Scene.IsValid() && Scene->Cameras.Num() > 0)
		{
			G.Draw = EScene3DTableDraw::CameraRays;
			G.Range = Rr; G.Azimuth = Ra; G.Elevation = FindColumnId(C, TEXT("A.4.17[2]"));
		}
	}
}

void AFusion3DScene::SetView(const FVector& Target, float YawDeg, float PitchDeg, float Distance, float InFovDeg)
{
	const FRotator R(PitchDeg, YawDeg, 0.f);
	CaptureComponent->SetWorldLocationAndRotation(Target - R.Vector() * Distance, R);
	FovDeg = InFovDeg;
	CaptureComponent->FOVAngle = InFovDeg;
}

void AFusion3DScene::Capture(FIntPoint Size)
{
	Size.X = FMath::Clamp(Size.X, 64, 2560);
	Size.Y = FMath::Clamp(Size.Y, 64, 1600);
	if (!RenderTarget)
	{
		RenderTarget = NewObject<UTextureRenderTarget2D>(this, TEXT("Fusion3DTarget"));
		RenderTarget->RenderTargetFormat = ETextureRenderTargetFormat::RTF_RGBA8;
		RenderTarget->ClearColor = FLinearColor(0.012f, 0.014f, 0.018f, 1.f);
		RenderTarget->bAutoGenerateMips = false;
		RenderTarget->InitAutoFormat(Size.X, Size.Y);
		RenderTarget->UpdateResourceImmediate(true);
		CaptureComponent->TextureTarget = RenderTarget;
	}
	else if (FMath::Abs(RenderTarget->SizeX - Size.X) > 2 || FMath::Abs(RenderTarget->SizeY - Size.Y) > 2)
	{
		RenderTarget->ResizeTarget(Size.X, Size.Y);
	}
	CaptureComponent->CaptureScene();
}

bool AFusion3DScene::Project(const FVector& World, FVector2D& OutUV) const
{
	const FVector D = CaptureComponent->GetComponentRotation().UnrotateVector(World - CaptureComponent->GetComponentLocation());
	if (D.X < 10.f) return false;                               // behind or too close (cm)
	const float TanH = FMath::Tan(FMath::DegreesToRadians(FovDeg * 0.5f));
	const float Aspect = RenderTarget && RenderTarget->SizeY > 0 ? (float)RenderTarget->SizeX / RenderTarget->SizeY : 16.f / 9.f;
	OutUV.X = 0.5f + 0.5f * (D.Y / D.X) / TanH;
	OutUV.Y = 0.5f - 0.5f * (D.Z / D.X) / (TanH / Aspect);
	return true;
}

bool AFusion3DScene::GetObjectCenter(int32 Id, FVector& Out) const
{
	if (const FVector* C = ObjectCenters.Find(Id)) { Out = *C; return true; }
	return false;
}

bool AFusion3DScene::GetCameraView(int32 Index, FVector& OutPos, float& OutYawDeg) const
{
	if (!Scene.IsValid() || !Scene->Cameras.IsValidIndex(Index)) return false;
	const FScene3DCamera& C = Scene->Cameras[Index];
	OutPos = ToUE(C.Pos);
	OutYawDeg = -FMath::RadiansToDegrees(C.Heading());
	return true;
}

// ---------------------------------------------------------------- drawing

void AFusion3DScene::AddLine(const FVector& A, const FVector& B, const FLinearColor& Color, float Thickness, uint8 Depth)
{
	Lines->BatchedLines.Add(FBatchedLine(A, B, Color, 0.f, Thickness, Depth));     // life time 0 = until cleared
}

void AFusion3DScene::AddPoint(const FVector& P, const FLinearColor& Color, float Size, uint8 Depth)
{
	Lines->BatchedPoints.Add(FBatchedPoint(P, Color, Size, 0.f, Depth));
}

void AFusion3DScene::AddSolidBox(const FVector& H, const FTransform& Xform, const FColor& Color)
{
	// same vertex / index layout as ULineBatchComponent::DrawSolidBox (drawn with the translucent debug mesh material)
	TArray<FVector> V;
	V.SetNum(8);
	V[0] = Xform.TransformPosition(FVector(-H.X, -H.Y,  H.Z));
	V[1] = Xform.TransformPosition(FVector( H.X, -H.Y,  H.Z));
	V[2] = Xform.TransformPosition(FVector(-H.X, -H.Y, -H.Z));
	V[3] = Xform.TransformPosition(FVector( H.X, -H.Y, -H.Z));
	V[4] = Xform.TransformPosition(FVector(-H.X,  H.Y,  H.Z));
	V[5] = Xform.TransformPosition(FVector( H.X,  H.Y,  H.Z));
	V[6] = Xform.TransformPosition(FVector(-H.X,  H.Y, -H.Z));
	V[7] = Xform.TransformPosition(FVector( H.X,  H.Y, -H.Z));
	static const TArray<int32> I = { 0,2,3, 0,3,1,  4,5,7, 4,7,6,  0,4,6, 0,6,2,  1,3,7, 1,7,5,  2,6,7, 2,7,3,  0,1,5, 0,5,4 };
	Lines->BatchedMeshes.Add(FBatchedMesh(V, I, Color, SDPG_World, 0.f));
}

void AFusion3DScene::ClearLines()
{
	Lines->BatchedLines.Reset();
	Lines->BatchedPoints.Reset();
	Lines->BatchedMeshes.Reset();
	Lines->MarkRenderStateDirty();
}

void AFusion3DScene::DrawBox(const FVector& CenterIso, const FVector& SizeIso, float YawIso, const FLinearColor& Edge,
	float Thickness, const FColor& Fill, bool bSolid, bool bHeading)
{
	const FVector H = SizeIso * 0.5f;
	FVector C[8];
	for (int32 i = 0; i < 8; ++i)
	{
		const FVector Local((i & 1) ? H.X : -H.X, (i & 2) ? H.Y : -H.Y, (i & 4) ? H.Z : -H.Z);
		C[i] = ToUE(CenterIso + RotZ(Local, YawIso));
	}
	static const int32 E[12][2] = { {0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7} };
	for (const auto& Pair : E)
	{
		AddLine(C[Pair[0]], C[Pair[1]], Edge, Thickness);
	}
	if (bHeading)
	{
		const FVector Top = CenterIso + FVector(0.f, 0.f, H.Z);
		AddLine(ToUE(Top), ToUE(Top + RotZ(FVector(H.X, 0.f, 0.f), YawIso)), Edge, Thickness);
	}
	if (bSolid)
	{
		const FVector Ext = FVector(H.X, H.Y, H.Z) * 100.f;
		AddSolidBox(Ext, FTransform(FRotator(0.f, -FMath::RadiansToDegrees(YawIso), 0.f), ToUE(CenterIso)), Fill);
	}
}

void AFusion3DScene::DrawStatic(const FScene3DOptions& Options)
{
	// Range rings every 10 m and the axes (same reference as the BEV video)
	const FLinearColor Ring(0.16f, 0.17f, 0.19f);
	for (int32 R = 10; R <= 70; R += 10)
	{
		const int32 N = 120;
		for (int32 i = 0; i < N; ++i)
		{
			const float A0 = 2.f * PI * i / N, A1 = 2.f * PI * (i + 1) / N;
			AddLine(ToUE(FVector(R * FMath::Cos(A0), R * FMath::Sin(A0), 0.f)), ToUE(FVector(R * FMath::Cos(A1), R * FMath::Sin(A1), 0.f)),
				R % 50 == 0 ? FLinearColor(0.24f, 0.25f, 0.28f) : Ring, 0.f);
		}
		if (Options.bLabels)
		{
			FScene3DLabel L; L.World = ToUE(FVector(R, 0.f, 0.f)); L.Text = FString::Printf(TEXT("%d m"), R); L.Color = FLinearColor(0.4f, 0.4f, 0.42f);
			Labels.Add(L);
		}
	}
	AddLine(ToUE(FVector(-70.f, 0.f, 0.f)), ToUE(FVector(70.f, 0.f, 0.f)), Ring, 0.f);
	AddLine(ToUE(FVector(0.f, -70.f, 0.f)), ToUE(FVector(0.f, 70.f, 0.f)), Ring, 0.f);

	if (!Scene.IsValid()) return;
	// Ego vehicle (translucent box) and its sensors
	DrawBox(Scene->EgoCenter, Scene->EgoSize, 0.f, FLinearColor(0.85f, 0.85f, 0.9f), 2.f, FColor(220, 220, 235, 110), true, true);
	for (const FScene3DSensor& S : Scene->Radars)
	{
		AddPoint(ToUE(S.Pos), FLinearColor(1.f, 0.3f, 1.f), 6.f);
		AddLine(ToUE(S.Pos), ToUE(S.Pos + RotZ(FVector(1.2f, 0.f, 0.f), S.Yaw)), FLinearColor(1.f, 0.3f, 1.f), 2.f);
	}
	AddPoint(ToUE(Scene->Lidar.Pos), FLinearColor::White, 7.f);

	if (Options.bFrustums)
	{
		const float Depth = 6.f;
		for (const FScene3DCamera& Cam : Scene->Cameras)
		{
			const bool bFront = Cam.Name == TEXT("CAM_FRONT");
			const FLinearColor Col = bFront ? FLinearColor(1.f, 0.85f, 0.2f) : FLinearColor(0.55f, 0.5f, 0.3f);
			const FVector O = ToUE(Cam.Pos);
			const FVector P[4] = {
				ToUE(Cam.Pos + Cam.PixelRay(0.f, 0.f) * Depth), ToUE(Cam.Pos + Cam.PixelRay(Cam.Width, 0.f) * Depth),
				ToUE(Cam.Pos + Cam.PixelRay(Cam.Width, Cam.Height) * Depth), ToUE(Cam.Pos + Cam.PixelRay(0.f, Cam.Height) * Depth) };
			for (int32 i = 0; i < 4; ++i)
			{
				AddLine(O, P[i], Col, bFront ? 2.f : 1.f);
				AddLine(P[i], P[(i + 1) % 4], Col, bFront ? 2.f : 1.f);
			}
			if (Options.bLabels)
			{
				FScene3DLabel L; L.World = ToUE(Cam.Pos + Cam.PixelRay(Cam.Cx, 0.f) * Depth); L.Text = Cam.Name; L.Color = Col * 0.9f;
				Labels.Add(L);
			}
		}
	}
}

void AFusion3DScene::Rebuild(int32 Frame, int32 SelectedId, int32 WindowCycles, const TArray<int32>& ChosenRows, const FScene3DOptions& Options)
{
	ClearLines();
	Labels.Reset();
	ObjectCenters.Reset();
	InfoText.Reset();
	if (!Data.IsValid() || !Data->Frames.IsValidIndex(Frame)) return;

	const FFusionFrame& F = Data->Frames[Frame];
	DrawStatic(Options);

	// ---- LiDAR sweep (points appended in one batch)
	int32 NumPoints = 0, NumGt = 0;
	double SweepTime = -1.0;
	const FScene3DCycle* SC = Scene.IsValid() ? Scene->FindCycle(F.Cycle) : nullptr;
	if (SC && Options.bLidar && SC->Count > 0 && Scene->Points.IsValidIndex(SC->Offset + SC->Count - 1))
	{
		Lines->BatchedPoints.Reserve(Lines->BatchedPoints.Num() + SC->Count);
		for (int32 i = SC->Offset; i < SC->Offset + SC->Count; ++i)
		{
			const FScene3DPoint& P = Scene->Points[i];
			const FLinearColor Col = Options.bLidarIntensity ? Ramp(P.Intensity / 60.f) : Ramp((P.Z / 100.f + 1.5f) / 5.f);
			Lines->BatchedPoints.Add(FBatchedPoint(FVector(P.X, -P.Y, P.Z), Col * 0.85f, 2.f, 0.f, SDPG_World));   // ISO cm -> UE cm
		}
		NumPoints = SC->Count;
		SweepTime = SC->LidarTime;
	}

	// ---- nuScenes ground truth (thin green, as in the video)
	if (SC && Options.bGroundTruth)
	{
		for (const FScene3DBox& B : SC->Gt)
		{
			DrawBox(B.Center, B.Size, B.Yaw, FLinearColor(0.15f, 0.75f, 0.25f), 1.f, FColor::Green, false, false);
		}
		NumGt = SC->Gt.Num();
	}

	// ---- fused objects (PMOI): translucent boxes, heading, velocity x 0.7 s, label
	for (const FFusionObject& O : F.Objects)
	{
		const TArray<FString>& V = O.Values;
		const FString Class = V.IsValidIndex(FFusionDataset::PmoiCol_Class) ? V[FFusionDataset::PmoiCol_Class] : FString();
		const FVector C(CellOr(V, FFusionDataset::PmoiCol_X, 0.f), CellOr(V, FFusionDataset::PmoiCol_Y, 0.f), CellOr(V, 11, 0.8f));
		const FVector Size(FMath::Max(0.3f, CellOr(V, 15, 4.f)), FMath::Max(0.3f, CellOr(V, 16, 1.8f)), FMath::Max(0.3f, CellOr(V, 17, 1.5f)));
		const float Yaw = CellOr(V, 14, 0.f);
		const bool bSel = O.Id == SelectedId;
		const FLinearColor Col = bSel ? FLinearColor(1.f, 1.f, 0.f) : ClassColor(Class);
		FColor Fill = Col.ToFColor(true);
		Fill.A = bSel ? 90 : 55;
		DrawBox(C, Size, Yaw, Col, bSel ? 7.f : 3.5f, Fill, true, true);
		const FVector Vel(CellOr(V, FFusionDataset::PmoiCol_Vx, 0.f), CellOr(V, FFusionDataset::PmoiCol_Vy, 0.f), 0.f);
		if (Vel.Size() > 0.3f)
		{
			const FVector From = C + FVector(0.f, 0.f, Size.Z * 0.5f);
			const FVector To = From + Vel * 0.7f;
			AddLine(ToUE(From), ToUE(To), Col, bSel ? 6.f : 3.f);
			const FVector Dir = Vel.GetSafeNormal() * 0.6f;
			AddLine(ToUE(To), ToUE(To - RotZ(Dir, 0.5f)), Col, bSel ? 6.f : 3.f);
			AddLine(ToUE(To), ToUE(To - RotZ(Dir, -0.5f)), Col, bSel ? 6.f : 3.f);
		}
		ObjectCenters.Add(O.Id, ToUE(C));
		FScene3DLabel L;
		L.World = ToUE(C + FVector(0.f, 0.f, Size.Z * 0.5f + 0.3f));
		L.Text = FString::Printf(TEXT("%d %s"), O.Id, *ShortClass(Class));
		L.Color = Col;
		L.ObjectId = O.Id;
		if (Options.bLabels || bSel) { Labels.Add(L); }
		else { L.Text.Reset(); Labels.Add(L); }           // keeps the object pickable without text
	}

	// ---- sensor detections of the window (as in the tabs): radar points, BEVFusion boxes, camera rays
	int32 NumDet = 0;
	if (Options.bDetections)
	{
		for (int32 t = 0; t < Data->Tables.Num(); ++t)
		{
			const FDetectionTable& T = Data->Tables[t];
			const FScene3DTableGeom& G = Geom[t];
			if (G.Draw == EScene3DTableDraw::None) continue;
			const int32 W = FMath::Max(WindowCycles, T.MinWindow);
			const int32 Chosen = ChosenRows.IsValidIndex(t) ? ChosenRows[t] : -1;
			for (int32 Cy = F.Cycle - W + 1; Cy <= F.Cycle; ++Cy)
			{
				const TArray<int32>* Rows = RowsByCycle[t].Find(Cy);
				if (!Rows) continue;
				const bool bCurrent = Cy == F.Cycle;
				for (const int32 r : *Rows)
				{
					const TArray<FString>& Row = T.Rows[r];
					const bool bLinked = SelectedId >= 0 && T.ObjectRef.IsValidIndex(r) && T.ObjectRef[r] == SelectedId;
					const bool bChosen = r == Chosen;
					++NumDet;
					if (G.Draw == EScene3DTableDraw::Points)
					{
						float X, Y;
						if (!CellNum(Row, G.X, X) || !CellNum(Row, G.Y, Y)) continue;
						const float Z = 0.5f + CellOr(Row, G.Range, 0.f) * FMath::Sin(CellOr(Row, G.Elevation, 0.f));
						FLinearColor Col = G.Doppler != INDEX_NONE ? DopplerColor(CellOr(Row, G.Doppler, 0.f)) : T.Color;
						if (!bCurrent) { Col *= 0.6f; }
						if (bLinked) { Col = FLinearColor::White; }
						AddPoint(ToUE(FVector(X, Y, Z)), Col, bChosen ? 16.f : bLinked ? 11.f : bCurrent ? 8.f : 5.f,
							bChosen || bLinked ? SDPG_Foreground : SDPG_World);
					}
					else if (G.Draw == EScene3DTableDraw::Boxes)
					{
						float X, Y;
						if (!CellNum(Row, G.X, X) || !CellNum(Row, G.Y, Y)) continue;
						const FVector Size(FMath::Max(0.2f, CellOr(Row, G.L, 1.f)), FMath::Max(0.2f, CellOr(Row, G.W, 1.f)), FMath::Max(0.2f, CellOr(Row, G.H, 1.5f)));
						const FLinearColor Col = bChosen || bLinked ? FLinearColor::White : T.Color;
						DrawBox(FVector(X, Y, CellOr(Row, G.Z, Size.Z * 0.5f)), Size, CellOr(Row, G.Yaw, 0.f), Col,
							bChosen ? 5.f : bLinked ? 3.f : 1.5f, FColor::White, false, false);
					}
					else if (G.Draw == EScene3DTableDraw::CameraRays)
					{
						const FString Sensor = Row.IsValidIndex(G.Sensor) ? Row[G.Sensor] : FString();
						const FScene3DCamera* Cam = Scene->Cameras.FindByPredicate([&Sensor](const FScene3DCamera& C) { return C.Name == Sensor; });
						float Range, Az;
						if (!Cam || !CellNum(Row, G.Range, Range) || !CellNum(Row, G.Azimuth, Az)) continue;
						const float Dir = Cam->Heading() + Az;
						const FVector Ground(Cam->Pos.X + Range * FMath::Cos(Dir), Cam->Pos.Y + Range * FMath::Sin(Dir), 0.f);
						FLinearColor Col = bChosen || bLinked ? FLinearColor::White : T.Color;
						if (!bCurrent && !bLinked && !bChosen) { Col *= 0.6f; }
						AddLine(ToUE(Cam->Pos), ToUE(Ground), Col * 0.7f, bChosen ? 4.f : 1.f);
						AddLine(ToUE(Ground), ToUE(Ground + FVector(0.f, 0.f, 1.6f)), Col, bChosen ? 8.f : 4.f);
					}
				}
			}
		}
	}

	Lines->MarkRenderStateDirty();
	InfoText = FString::Printf(TEXT("Cycle %d   t = %.2f s   |   LiDAR %s   |   %d fused objects   %d detections (window)   %d GT"),
		F.Cycle, F.Time,
		NumPoints > 0 ? *FString::Printf(TEXT("sweep t = %.3f s, %d points"), SweepTime, NumPoints) : TEXT("off"),
		F.Objects.Num(), NumDet, NumGt);
}
