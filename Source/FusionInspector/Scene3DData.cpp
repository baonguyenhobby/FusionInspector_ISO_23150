#include "Scene3DData.h"
#include "FusionInspector.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
	FVector ReadVec(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, const FVector& Default)
	{
		const TArray<TSharedPtr<FJsonValue>>* A = nullptr;
		if (O.IsValid() && O->TryGetArrayField(Field, A) && A->Num() >= 3)
		{
			return FVector((*A)[0]->AsNumber(), (*A)[1]->AsNumber(), (*A)[2]->AsNumber());
		}
		return Default;
	}
}

float FScene3DCamera::Heading() const
{
	// optical axis = third column of the camera -> ego rotation
	return FMath::Atan2(Rot.M[1][2], Rot.M[0][2]);
}

bool FScene3DData::Load(const FString& JsonPath, FString& OutError)
{
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *JsonPath))
	{
		OutError = FString::Printf(TEXT("Cannot read %s"), *JsonPath);
		return false;
	}
	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Text);
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		OutError = FString::Printf(TEXT("JSON parse error in %s: %s"), *JsonPath, *Reader->GetErrorMessage());
		return false;
	}
	FString Format;
	Root->TryGetStringField(TEXT("format"), Format);
	if (Format != TEXT("FusionInspector/scene3d-1"))
	{
		OutError = FString::Printf(TEXT("%s: expected format \"FusionInspector/scene3d-1\", found \"%s\""), *JsonPath, *Format);
		return false;
	}
	Root->TryGetStringField(TEXT("scene"), Scene);
	Root->TryGetNumberField(TEXT("first_cycle"), FirstCycle);

	const TSharedPtr<FJsonObject>* Ego = nullptr;
	if (Root->TryGetObjectField(TEXT("ego"), Ego))
	{
		EgoSize = ReadVec(*Ego, TEXT("size"), EgoSize);
		EgoCenter = ReadVec(*Ego, TEXT("center"), EgoCenter);
	}

	const TArray<TSharedPtr<FJsonValue>>* CamArray = nullptr;
	if (Root->TryGetArrayField(TEXT("cameras"), CamArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *CamArray)
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			if (!O.IsValid()) continue;
			FScene3DCamera C;
			O->TryGetStringField(TEXT("name"), C.Name);
			C.Pos = ReadVec(O, TEXT("pos"), FVector::ZeroVector);
			const TArray<TSharedPtr<FJsonValue>>* Rows = nullptr;
			if (O->TryGetArrayField(TEXT("rot"), Rows) && Rows->Num() == 3)
			{
				for (int32 r = 0; r < 3; ++r)
				{
					const TArray<TSharedPtr<FJsonValue>>& Row = (*Rows)[r]->AsArray();
					for (int32 c = 0; c < 3 && c < Row.Num(); ++c) { C.Rot.M[r][c] = Row[c]->AsNumber(); }
				}
			}
			Cameras.Add(C);
		}
	}
	const TArray<TSharedPtr<FJsonValue>>* CycleArray = nullptr;
	if (Root->TryGetArrayField(TEXT("cycles"), CycleArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *CycleArray)
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			if (!O.IsValid()) continue;
			FScene3DCycle C;
			O->TryGetNumberField(TEXT("cycle"), C.Cycle);
			O->TryGetNumberField(TEXT("t"), C.Time);
			const TArray<TSharedPtr<FJsonValue>>* GtArray = nullptr;
			if (O->TryGetArrayField(TEXT("gt"), GtArray))
			{
				for (const TSharedPtr<FJsonValue>& G : *GtArray)
				{
					const TArray<TSharedPtr<FJsonValue>>& A = G->AsArray();
					if (A.Num() < 8) continue;
					FScene3DBox B;
					B.Class = A[0]->AsString();
					B.Center = FVector(A[1]->AsNumber(), A[2]->AsNumber(), A[3]->AsNumber());
					B.Size = FVector(A[4]->AsNumber(), A[5]->AsNumber(), A[6]->AsNumber());
					B.Yaw = A[7]->AsNumber();
					C.Gt.Add(B);
				}
			}
			Cycles.Add(MoveTemp(C));
		}
	}

	if (Cycles.Num() == 0)
	{
		OutError = FString::Printf(TEXT("%s has no cycles"), *JsonPath);
		return false;
	}
	UE_LOG(LogFusionInspector, Log, TEXT("3D scene: %d cycles, %d cameras from %s"),
		Cycles.Num(), Cameras.Num(), *JsonPath);
	return true;
}

const FScene3DCycle* FScene3DData::FindCycle(int32 Cycle) const
{
	const int32 Index = Cycle - FirstCycle;
	if (Cycles.IsValidIndex(Index) && Cycles[Index].Cycle == Cycle) return &Cycles[Index];
	for (const FScene3DCycle& C : Cycles) { if (C.Cycle == Cycle) return &C; }
	return nullptr;
}

bool FScene3DData::LoadDrive(const FString& JsonPath)
{
	Drive.Reset();
	FString Text;
	if (!FPaths::FileExists(JsonPath) || !FFileHelper::LoadFileToString(Text, *JsonPath)) return false;
	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Text);
	FString Format, DriveScene;
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid() || !Root->TryGetStringField(TEXT("format"), Format)
		|| Format != TEXT("FusionInspector/drive-1"))
	{
		UE_LOG(LogFusionInspector, Warning, TEXT("Road data not loaded: %s is not a FusionInspector/drive-1 file"), *JsonPath);
		return false;
	}
	Root->TryGetStringField(TEXT("scene"), DriveScene);
	if (DriveScene != Scene)
	{
		UE_LOG(LogFusionInspector, Warning, TEXT("Road data belongs to \"%s\", not to \"%s\": not used"), *DriveScene, *Scene);
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>* Sequences = nullptr;
	if (!Root->TryGetArrayField(TEXT("sequences"), Sequences)) return false;
	int32 NumStrips = 0;
	for (const TSharedPtr<FJsonValue>& SV : *Sequences)
	{
		const TSharedPtr<FJsonObject> SO = SV->AsObject();
		if (!SO.IsValid()) continue;
		FScene3DDriveSequence& Seq = Drive.AddDefaulted_GetRef();
		SO->TryGetNumberField(TEXT("first_cycle"), Seq.FirstCycle);
		const TArray<TSharedPtr<FJsonValue>>* Rows = nullptr;
		if (SO->TryGetArrayField(TEXT("ego"), Rows))
		{
			for (const TSharedPtr<FJsonValue>& RV : *Rows)
			{
				const TArray<TSharedPtr<FJsonValue>>& A = RV->AsArray();
				FScene3DEgoPose& P = Seq.Ego.AddDefaulted_GetRef();
				if (A.Num() < 4) continue;
				P.Pos = FVector2D(A[0]->AsNumber(), A[1]->AsNumber());
				P.Yaw = A[2]->AsNumber();
				P.SpeedKmh = A[3]->AsNumber();
				if (A.Num() > 4) { P.Departure = A[4]->AsNumber(); }
			}
		}
		if (SO->TryGetArrayField(TEXT("strips"), Rows))
		{
			for (const TSharedPtr<FJsonValue>& RV : *Rows)
			{
				const TArray<TSharedPtr<FJsonValue>>& A = RV->AsArray();      // width, x0, y0, x1, y1, ...
				if (A.Num() < 5) continue;
				FScene3DDriveStrip& S = Seq.Strips.AddDefaulted_GetRef();
				S.Width = A[0]->AsNumber();
				for (int32 i = 1; i + 1 < A.Num(); i += 2)
				{
					const FVector2D P(A[i]->AsNumber(), A[i + 1]->AsNumber());
					S.Min = i == 1 ? P : FVector2D(FMath::Min(S.Min.X, P.X), FMath::Min(S.Min.Y, P.Y));
					S.Max = i == 1 ? P : FVector2D(FMath::Max(S.Max.X, P.X), FMath::Max(S.Max.Y, P.Y));
					S.Points.Add(P);
				}
				++NumStrips;
			}
		}
	}
	UE_LOG(LogFusionInspector, Log, TEXT("Road data: %d recordings, %d road markings from %s"), Drive.Num(), NumStrips, *JsonPath);
	return Drive.Num() > 0;
}

const FScene3DDriveSequence* FScene3DData::FindDrive(int32 Cycle) const
{
	for (const FScene3DDriveSequence& S : Drive)
	{
		if (S.Ego.IsValidIndex(Cycle - S.FirstCycle)) return &S;
	}
	return nullptr;
}
