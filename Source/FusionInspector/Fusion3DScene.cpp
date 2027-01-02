#include "Fusion3DScene.h"
#include "FusionDataset.h"
#include "Scene3DData.h"
#include "FusionInspector.h"
#include "Components/SceneComponent.h"

namespace
{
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

	FString ShortClass(const FString& Class)
	{
		FString S = Class;
		S.RemoveFromStart(TEXT("PMOCT_"));
		return S;
	}
}

AFusion3DScene::AFusion3DScene()
{
	PrimaryActorTick.bCanEverTick = false;

	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	RootComponent = Root;
}

void AFusion3DScene::SetData(TSharedPtr<const FFusionDataset> InData, TSharedPtr<const FScene3DData> InScene)
{
	Data = InData;
	Scene = InScene;
}

void AFusion3DScene::SetView(const FVector& Target, float YawDeg, float PitchDeg, float Distance, float InFovDeg)
{
	ViewRot = FRotator(PitchDeg, YawDeg, 0.f);
	ViewPos = Target - ViewRot.Vector() * Distance;
	FovDeg = InFovDeg;
}

bool AFusion3DScene::Project(const FVector& World, FVector2D& OutUV) const
{
	const FVector D = ViewRot.UnrotateVector(World - ViewPos);
	if (D.X < 10.f) return false;                               // behind or too close (cm)
	const float TanH = FMath::Tan(FMath::DegreesToRadians(FovDeg * 0.5f));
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

// ---------------------------------------------------------------- content

void AFusion3DScene::Rebuild(int32 Frame, int32 SelectedId, const FScene3DOptions& Options)
{
	Labels.Reset();
	ObjectCenters.Reset();
	InfoText.Reset();
	DriveFrame = FDriveFrame();
	if (!Data.IsValid() || !Data->Frames.IsValidIndex(Frame)) return;
	const FFusionFrame& F = Data->Frames[Frame];

	// Ego vehicle; the truck's trailer comes from the annotations of the data set
	const FVector EgoSize = Scene.IsValid() ? Scene->EgoSize : FVector(4.084f, 1.73f, 1.562f);
	const FVector EgoCenter = Scene.IsValid() ? Scene->EgoCenter : FVector(1.385f, 0.f, 0.781f);
	const float Front = EgoCenter.X + 0.5f * EgoSize.X;
	FDriveObject Ego;
	Ego.bEgo = true;
	Ego.Shape = EgoSize.Z > 2.5f ? EDriveShape::Truck : EDriveShape::Car;
	Ego.Pos = FVector2D(EgoCenter.X, EgoCenter.Y);
	Ego.L = EgoSize.X; Ego.W = EgoSize.Y; Ego.H = EgoSize.Z;
	if (const FScene3DCycle* SC = Scene.IsValid() ? Scene->FindCycle(F.Cycle) : nullptr)
	{
		for (const FScene3DBox& B : SC->Gt)
		{
			if (B.Class != TEXT("ego_trailer")) continue;
			FDriveObject T;
			T.bEgo = true;
			T.Shape = EDriveShape::Trailer;
			T.Pos = FVector2D(B.Center.X, B.Center.Y);
			T.Yaw = B.Yaw; T.L = B.Size.X; T.W = B.Size.Y; T.H = B.Size.Z;
			DriveFrame.Objects.Add(T);
			const float TrailerFront = B.Center.X + 0.5f * B.Size.X;      // only the cab stands out in front of the trailer
			if (TrailerFront > Front - Ego.L && TrailerFront < Front - 1.5f)
			{
				Ego.L = Front - TrailerFront;
				Ego.Pos.X = Front - 0.5f * Ego.L;
			}
			break;
		}
	}
	DriveFrame.Objects.Add(Ego);
	DriveFrame.PathWidth = 0.8f * EgoSize.Y;

	// Road markings and the path of the next 5 s, moved from the fixed ground frame into the ego frame
	if (const FScene3DDriveSequence* Seq = Scene.IsValid() ? Scene->FindDrive(F.Cycle) : nullptr)
	{
		const int32 Now = F.Cycle - Seq->FirstCycle;
		const FScene3DEgoPose& E = Seq->Ego[Now];
		const float C = FMath::Cos(E.Yaw), S = FMath::Sin(E.Yaw);
		const auto ToEgo = [&E, C, S](const FVector2D& P)
		{
			const FVector2D D = P - E.Pos;
			return FVector2D(C * D.X + S * D.Y, -S * D.X + C * D.Y);
		};
		DriveFrame.SpeedKmh = E.SpeedKmh;
		DriveFrame.Departure = E.Departure;
		const float Reach = 140.f;
		for (const FScene3DDriveStrip& Strip : Seq->Strips)
		{
			if (Strip.Min.X > E.Pos.X + Reach || Strip.Max.X < E.Pos.X - Reach || Strip.Min.Y > E.Pos.Y + Reach || Strip.Max.Y < E.Pos.Y - Reach) continue;
			FDriveStrip& Out = DriveFrame.Strips.AddDefaulted_GetRef();
			Out.Width = Strip.Width;
			for (const FVector2D& P : Strip.Points) { Out.Points.Add(ToEgo(P)); }
		}
		// Positions of the next 5 s (up to the end of the recording), then straight on
		TArray<FVector2D> P;
		TArray<float> Dist;
		for (int32 i = Now; i < FMath::Min(Now + 101, Seq->Ego.Num()); ++i)
		{
			P.Add(ToEgo(Seq->Ego[i].Pos));
			Dist.Add(P.Num() > 1 ? Dist.Last() + FVector2D::Distance(P[P.Num() - 1], P[P.Num() - 2]) : 0.f);
		}
		FVector2D Dir(1.f, 0.f);
		const FVector2D Tail = P.Last() - P[FMath::Max(0, P.Num() - 11)];
		if (Tail.Size() > 0.2f) { Dir = Tail / Tail.Size(); }
		const float Length = E.SpeedKmh / 3.6f * 5.f;
		if (Length > 2.f)
		{
			int32 k = 0;
			for (float D = 0.f; D <= Length; D += 2.f)
			{
				const float At = Front + D;
				if (At >= Dist.Last()) { DriveFrame.Path.Add(P.Last() + Dir * (At - Dist.Last())); continue; }
				while (k + 2 < P.Num() && Dist[k + 1] < At) { ++k; }
				const float T = FMath::Clamp((At - Dist[k]) / FMath::Max(Dist[k + 1] - Dist[k], 1e-4f), 0.f, 1.f);
				DriveFrame.Path.Add(P[k] + (P[k + 1] - P[k]) * T);
			}
		}
	}

	// Fused objects. Position, heading and class are the fused values; the size is limited to what is plausible for the shape,
	// because a partly visible vehicle is measured too small.
	int32 Lead = INDEX_NONE;
	float LeadX = 1e9f;
	for (const FFusionObject& O : F.Objects)
	{
		const TArray<FString>& V = O.Values;
		const FString Class = V.IsValidIndex(FFusionDataset::PmoiCol_Class) ? V[FFusionDataset::PmoiCol_Class] : FString();
		FDriveObject D;
		D.Id = O.Id;
		D.bSelected = O.Id == SelectedId;
		D.Pos = FVector2D(CellOr(V, FFusionDataset::PmoiCol_X, 0.f), CellOr(V, FFusionDataset::PmoiCol_Y, 0.f));
		D.Yaw = CellOr(V, 14, 0.f);
		const float L = CellOr(V, 15, 4.5f), W = CellOr(V, 16, 1.8f), H = CellOr(V, 17, 1.5f);
		if (Class.Contains(TEXT("Pedestrian"))) { D.Shape = EDriveShape::Pedestrian; }
		else if (Class.Contains(TEXT("Bicycle")) || Class.Contains(TEXT("Motor"))) { D.Shape = EDriveShape::Bicycle; }
		else if (Class.Contains(TEXT("Bus"))) { D.Shape = EDriveShape::Bus; }
		else if (Class.Contains(TEXT("Truck"))) { D.Shape = EDriveShape::Truck; }
		else if (Class.Contains(TEXT("Car")) || (L < 5.5f && H < 2.1f)) { D.Shape = EDriveShape::Car; }
		else { D.Shape = L < 7.5f ? EDriveShape::Van : EDriveShape::Truck; }
		const auto Limit = [&D, L, W, H](float L0, float L1, float W0, float W1, float H0, float H1)
		{
			D.L = FMath::Clamp(L, L0, L1); D.W = FMath::Clamp(W, W0, W1); D.H = FMath::Clamp(H, H0, H1);
		};
		switch (D.Shape)
		{
		case EDriveShape::Car:   Limit(3.8f, 5.0f, 1.75f, 1.95f, 1.4f, 1.75f); break;
		case EDriveShape::Van:   Limit(4.6f, 7.2f, 1.9f, 2.2f, 1.9f, 2.8f); break;
		case EDriveShape::Truck: Limit(6.0f, 18.5f, 2.3f, 2.6f, 2.8f, 4.1f); break;
		case EDriveShape::Bus:   Limit(9.0f, 18.0f, 2.4f, 2.6f, 2.9f, 3.4f); break;
		default:                 Limit(0.6f, 0.6f, 0.6f, 0.6f, 1.5f, 1.9f); break;
		}
		const int32 Index = DriveFrame.Objects.Add(D);

		// next vehicle on the path
		if (D.Shape != EDriveShape::Pedestrian && D.Shape != EDriveShape::Bicycle && D.Pos.X > Front && D.Pos.X < LeadX)
		{
			for (const FVector2D& Q : DriveFrame.Path)
			{
				if (FVector2D::Distance(Q, D.Pos) < 1.9f) { Lead = Index; LeadX = D.Pos.X; break; }
			}
		}

		const FVector Center(D.Pos.X, D.Pos.Y, 0.5f * D.H);
		ObjectCenters.Add(O.Id, ToUE(Center));
		FScene3DLabel Label;
		Label.World = ToUE(FVector(D.Pos.X, D.Pos.Y, D.H + 0.4f));
		Label.ObjectId = O.Id;                                  // pickable; only the selected object gets a text
		if (D.bSelected)
		{
			const float Speed = FVector2D(CellOr(V, FFusionDataset::PmoiCol_Vx, 0.f), CellOr(V, FFusionDataset::PmoiCol_Vy, 0.f)).Size() * 3.6f;
			Label.Text = FString::Printf(TEXT("%d %s   %.0f km/h   %.0f m"), O.Id, *ShortClass(Class), Speed, D.Pos.Size());
			Label.Color = FLinearColor(0.02f, 0.16f, 0.90f);
		}
		Labels.Add(Label);
	}
	if (Lead != INDEX_NONE)
	{
		FDriveObject& D = DriveFrame.Objects[Lead];
		D.bLead = true;
		DriveFrame.Lead = Lead;
		DriveFrame.LeadGap = FMath::Max(0.f, D.Pos.X - 0.5f * D.L - Front);
		DriveFrame.bGapTooSmall = DriveFrame.LeadGap < 2.f + Options.GapTime * DriveFrame.SpeedKmh / 3.6f;
		// the free space ends at the vehicle
		while (DriveFrame.Path.Num() > 2 && DriveFrame.Path.Last().X > D.Pos.X - 0.5f * D.L) { DriveFrame.Path.RemoveAt(DriveFrame.Path.Num() - 1); }
	}
	InfoText = FString::Printf(TEXT("Cycle %d   t = %.2f s   |   %d fused objects"), F.Cycle, F.Time, F.Objects.Num());
}
