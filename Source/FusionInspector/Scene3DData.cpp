#include "Scene3DData.h"
#include "FusionInspector.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/Compression.h"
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

FVector FScene3DCamera::PixelRay(float U, float V) const
{
	const FVector C((U - Cx) / Fx, (V - Cy) / Fy, 1.f);        // camera frame
	return FVector(
		Rot.M[0][0] * C.X + Rot.M[0][1] * C.Y + Rot.M[0][2] * C.Z,
		Rot.M[1][0] * C.X + Rot.M[1][1] * C.Y + Rot.M[1][2] * C.Z,
		Rot.M[2][0] * C.X + Rot.M[2][1] * C.Y + Rot.M[2][2] * C.Z);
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
			double D = 0.0;
			if (O->TryGetNumberField(TEXT("fx"), D)) C.Fx = D;
			if (O->TryGetNumberField(TEXT("fy"), D)) C.Fy = D;
			if (O->TryGetNumberField(TEXT("cx"), D)) C.Cx = D;
			if (O->TryGetNumberField(TEXT("cy"), D)) C.Cy = D;
			if (O->TryGetNumberField(TEXT("width"), D)) C.Width = D;
			if (O->TryGetNumberField(TEXT("height"), D)) C.Height = D;
			Cameras.Add(C);
		}
	}
	const TArray<TSharedPtr<FJsonValue>>* RadarArray = nullptr;
	if (Root->TryGetArrayField(TEXT("radars"), RadarArray))
	{
		for (const TSharedPtr<FJsonValue>& V : *RadarArray)
		{
			const TSharedPtr<FJsonObject> O = V->AsObject();
			if (!O.IsValid()) continue;
			FScene3DSensor S;
			O->TryGetStringField(TEXT("name"), S.Name);
			S.Pos = ReadVec(O, TEXT("pos"), FVector::ZeroVector);
			double Yaw = 0.0;
			O->TryGetNumberField(TEXT("yaw"), Yaw);
			S.Yaw = Yaw;
			Radars.Add(S);
		}
	}
	const TSharedPtr<FJsonObject>* LidarObj = nullptr;
	if (Root->TryGetObjectField(TEXT("lidar"), LidarObj))
	{
		(*LidarObj)->TryGetStringField(TEXT("name"), Lidar.Name);
		Lidar.Pos = ReadVec(*LidarObj, TEXT("pos"), FVector(0.943f, 0.f, 1.84f));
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
			O->TryGetNumberField(TEXT("offset"), C.Offset);
			O->TryGetNumberField(TEXT("count"), C.Count);
			double Lt = -1.0;
			if (O->TryGetNumberField(TEXT("lidar_t"), Lt)) { C.LidarTime = Lt; }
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

	// LiDAR points: zlib streams (points_N.bin, concatenated in order) of int16 x, y, z [cm] + uint8 intensity
	const TSharedPtr<FJsonObject>* PointsObj = nullptr;
	if (Root->TryGetObjectField(TEXT("points"), PointsObj))
	{
		TArray<uint8> Raw;
		bool bOk = true;
		const TArray<TSharedPtr<FJsonValue>>* Files = nullptr;
		if ((*PointsObj)->TryGetArrayField(TEXT("files"), Files))
		{
			for (const TSharedPtr<FJsonValue>& V : *Files)
			{
				const TSharedPtr<FJsonObject> O = V->AsObject();
				FString File;
				int32 RawBytes = 0;
				if (!O.IsValid() || !O->TryGetStringField(TEXT("file"), File) || !O->TryGetNumberField(TEXT("raw_bytes"), RawBytes)) { bOk = false; break; }
				TArray<uint8> Compressed;
				const FString BinPath = FPaths::Combine(FPaths::GetPath(JsonPath), File);
				const int32 At = Raw.Num();
				Raw.AddUninitialized(RawBytes);
				if (!FFileHelper::LoadFileToArray(Compressed, *BinPath)
					|| !FCompression::UncompressMemory(NAME_Zlib, Raw.GetData() + At, RawBytes, Compressed.GetData(), Compressed.Num()))
				{
					UE_LOG(LogFusionInspector, Warning, TEXT("Cannot read or decompress %s: 3D view without LiDAR points"), *BinPath);
					bOk = false;
					break;
				}
			}
		}
		if (bOk && Raw.Num() > 0)
		{
			const int32 N = Raw.Num() / 7;
			Points.SetNumUninitialized(N);
			const uint8* P = Raw.GetData();
			for (int32 i = 0; i < N; ++i, P += 7)
			{
				FScene3DPoint& Q = Points[i];
				Q.X = (int16)(P[0] | (P[1] << 8));
				Q.Y = (int16)(P[2] | (P[3] << 8));
				Q.Z = (int16)(P[4] | (P[5] << 8));
				Q.Intensity = P[6];
			}
		}
	}

	if (Cycles.Num() == 0)
	{
		OutError = FString::Printf(TEXT("%s has no cycles"), *JsonPath);
		return false;
	}
	UE_LOG(LogFusionInspector, Log, TEXT("3D scene: %d cycles, %d LiDAR points, %d cameras, %d radars from %s"),
		Cycles.Num(), Points.Num(), Cameras.Num(), Radars.Num(), *JsonPath);
	return true;
}

const FScene3DCycle* FScene3DData::FindCycle(int32 Cycle) const
{
	const int32 Index = Cycle - FirstCycle;
	if (Cycles.IsValidIndex(Index) && Cycles[Index].Cycle == Cycle) return &Cycles[Index];
	for (const FScene3DCycle& C : Cycles) { if (C.Cycle == Cycle) return &C; }
	return nullptr;
}
