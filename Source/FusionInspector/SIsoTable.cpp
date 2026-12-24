#include "SIsoTable.h"
#include "Widgets/Views/STableRow.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Styling/CoreStyle.h"

namespace
{
	class SIsoTableRow : public SMultiColumnTableRow<FIsoRowPtr>
	{
	public:
		SLATE_BEGIN_ARGS(SIsoTableRow) {}
		SLATE_ARGUMENT(FIsoRowPtr, Item)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs, const TSharedRef<STableViewBase>& OwnerTable)
		{
			Item = InArgs._Item;
			SMultiColumnTableRow<FIsoRowPtr>::Construct(FSuperRowType::FArguments(), OwnerTable);
		}

		virtual TSharedRef<SWidget> GenerateWidgetForColumn(const FName& ColumnName) override
		{
			const int32 Index = FCString::Atoi(*ColumnName.ToString().RightChop(1));   // columns are named C0, C1, ...
			const FString Text = (Item.IsValid() && Item->Cells.IsValidIndex(Index)) ? Item->Cells[Index] : FString();
			return SNew(SBox)
				.Padding(FMargin(4.f, 1.f))
				[
					SNew(STextBlock)
					.Text(FText::FromString(Text))
					.ToolTipText(FText::FromString(Text))
					.Font(FCoreStyle::GetDefaultFontStyle("Regular", 9))
					.ColorAndOpacity(FSlateColor(Item.IsValid() ? Item->Color : FLinearColor::White))
				];
		}

	private:
		FIsoRowPtr Item;
	};
}

void SIsoTable::Construct(const FArguments& InArgs)
{
	Header = SNew(SHeaderRow);
	List = SNew(SListView<FIsoRowPtr>)
		.ListItemsSource(&Rows)
		.OnGenerateRow(this, &SIsoTable::OnGenerateRow)
		.SelectionMode(ESelectionMode::Single)
		.HeaderRow(Header);

	ChildSlot
	[
		SNew(SScrollBox)
		.Orientation(Orient_Horizontal)
		+ SScrollBox::Slot()
		[
			List.ToSharedRef()
		]
	];
}

void SIsoTable::SetColumns(const TArray<FString>& HeaderLines, const TArray<FString>& Tooltips, const TArray<float>& Widths)
{
	Header->ClearColumns();
	for (int32 i = 0; i < HeaderLines.Num(); ++i)
	{
		Header->AddColumn(
			SHeaderRow::Column(FName(*FString::Printf(TEXT("C%d"), i)))
			.DefaultLabel(FText::FromString(HeaderLines[i]))
			.DefaultTooltip(FText::FromString(Tooltips.IsValidIndex(i) ? Tooltips[i] : HeaderLines[i]))
			.ManualWidth(Widths.IsValidIndex(i) ? Widths[i] : 90.f));
	}
	List->RebuildList();   // existing row widgets were built for the old columns
}

void SIsoTable::SetRows(TArray<FIsoRowPtr>&& InRows)
{
	Rows = MoveTemp(InRows);
	List->RequestListRefresh();
}

TSharedRef<ITableRow> SIsoTable::OnGenerateRow(FIsoRowPtr Item, const TSharedRef<STableViewBase>& OwnerTable)
{
	return SNew(SIsoTableRow, OwnerTable).Item(Item);
}
